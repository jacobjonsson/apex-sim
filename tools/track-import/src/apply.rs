//! Applying the hand edits ([`crate::edits`], APE-413) during a build, each
//! as close to the measurement it corrects as it can go, so the build's
//! own smoothing and checks carry on from there:
//!
//! - `[start]`: the build's start point (`build::Settings::start`);
//! - `[[centreline]]`: spliced into the OpenStreetMap outline before it is
//!   resampled and smoothed ([`splice`]);
//! - `[[edge]]`: a measured edge in the edge search
//!   (`build::Settings::forced_edges`);
//! - `[[kerb]]`, `[[runoff]]`: the kerbs and run-off zones after they are
//!   measured (or listed), over the stretch from `from` to `to`, each taken
//!   to the leg of the lap it lies beside on the edit's side
//!   ([`stretch_s`]): delete removes or trims (`replace = "whole"`: removes)
//!   what overlaps it on that side, set does that and puts the new one in;
//! - `[[corner]]`: where each name falls, in the report only ([`corners`]);
//! - `[[barrier]]`: added to or deleted from the measured barriers before
//!   the scenery is written;
//! - `[[stand]]`: added to the recipe's `[[stand]]` list;
//! - `[pit_lane]`: the recipe's pit-lane width, and the lane's centreline in
//!   place of OpenStreetMap's (in `pipeline`);
//! - `[[elevation]]`: the road's height and bank after the build measured
//!   and smoothed them, before the knots, the ground beside following
//!   (`build::Settings::elevation`, [`crate::elevation`]).
//!
//! Each edit's outcome ([`Outcome`]) goes into the console report and the
//! build summary.

use crate::edits::{Action, BarrierAction, BarrierEdit, CornerName, Edits, ElevationMode, ElevationWhat, GridPoint, KerbEdit, Replace, RunoffEdit, Side, StandEdit};
use crate::{barriers, build, elevation, kerbs, runoff, stands};
use apex_core::math::Vec3;
use apex_track::scenery::BarrierKind;
use apex_track::{KerbKind, RunoffDefinition, RunoffSide, RunoffSurface, Station, Track};
use serde::Serialize;

type P = (f64, f64);

/// A centreline edit's ends must lie this close to the outline [m].
pub const SPLICE_REACH: f64 = 30.0;
/// A barrier delete removes the barriers this close to its point [m].
pub const BARRIER_DELETE_RADIUS: f64 = 2.0;
/// Kerbs or zones trimmed by an edit keep this clear of its stretch [m]
/// (no station on both: the track refuses overlaps on one side).
const TRIM_GAP: f64 = 1.0;
/// Pieces left shorter than this by a trim are dropped [m].
const MIN_PIECE: f64 = 2.0;

/// What became of one edit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    Applied,
    /// Disabled (`enabled = false`).
    Skipped,
    /// Could not be applied (the message says why); the build goes on
    /// without it.
    Failed,
}

impl Status {
    pub fn name(self) -> &'static str {
        match self {
            Self::Applied => "applied",
            Self::Skipped => "skipped",
            Self::Failed => "failed",
        }
    }
}

/// One edit's outcome.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Outcome {
    pub id: String,
    /// `start`, `centreline`, `edge`, `kerb`, `runoff`, `barrier`, `stand`
    /// or `pit_lane`.
    pub kind: &'static str,
    pub status: Status,
    pub message: String,
}

impl Outcome {
    pub fn new(id: &str, kind: &'static str, status: Status, message: impl Into<String>) -> Self {
        Self { id: id.to_string(), kind, status, message: message.into() }
    }

    /// Its line in the console report.
    pub fn line(&self) -> String {
        format!("edit {} {}: {}{}", self.kind, self.id, self.status.name(), if self.message.is_empty() { String::new() } else { format!(", {}", self.message) })
    }
}

fn skipped(id: &str, kind: &'static str) -> Outcome {
    Outcome::new(id, kind, Status::Skipped, "disabled (enabled = false)")
}

fn p(g: &GridPoint) -> P {
    (g[0], g[1])
}

fn dist(a: P, b: P) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

/// The cross-section sides (0 right, 1 left) an edit's side covers.
fn sides(s: Side) -> &'static [usize] {
    match s {
        Side::Right => &[0],
        Side::Left => &[1],
        Side::Both => &[0, 1],
    }
}

// ---- centreline ----

/// `outline` (closed, in driving order) with the stretch between its
/// points nearest `points`' first and last replaced by `points`. Refused if
/// either end is over [`SPLICE_REACH`] from the outline, or `points` runs
/// against the driving direction (its first point's nearest comes more than
/// half a lap before its last's).
pub fn splice(outline: &[P], points: &[GridPoint]) -> Result<Vec<P>, String> {
    let n = outline.len();
    if n < 3 || points.len() < 2 {
        return Err("needs an outline and two or more points".into());
    }
    let nearest = |q: P| (0..n).map(|i| (i, dist(outline[i], q))).min_by(|a, b| a.1.total_cmp(&b.1)).unwrap_or((0, f64::INFINITY));
    let (first, last) = (p(&points[0]), p(&points[points.len() - 1]));
    let ((i0, d0), (i1, d1)) = (nearest(first), nearest(last));
    if d0 > SPLICE_REACH || d1 > SPLICE_REACH {
        return Err(format!("its ends are {d0:.1} m and {d1:.1} m from the outline (at most {SPLICE_REACH} m)"));
    }
    if i0 == i1 {
        return Err("its ends meet the outline at the same point".into());
    }
    // The outline's length forward from i0 to i1, against the lap's.
    let seg = |i: usize| dist(outline[i], outline[(i + 1) % n]);
    let lap: f64 = (0..n).map(seg).sum();
    let forward: f64 = (0..(i1 + n - i0) % n).map(|k| seg((i0 + k) % n)).sum();
    if forward > 0.5 * lap {
        return Err(format!("it runs against the driving direction (from its first to its last point is {forward:.0} m of the {lap:.0} m lap forward)"));
    }
    // The drawn points, then the outline from after i1 round to before i0.
    let mut out: Vec<P> = points.iter().map(p).collect();
    let keep = (i0 + n - i1) % n;
    out.extend((1..keep).map(|k| outline[(i1 + k) % n]));
    Ok(out)
}

/// The outline with every enabled `[[centreline]]` spliced in, in file
/// order.
pub fn centrelines(mut outline: Vec<P>, edits: &Edits, out: &mut Vec<Outcome>) -> Vec<P> {
    for e in &edits.centrelines {
        if !e.enabled {
            out.push(skipped(&e.id, "centreline"));
            continue;
        }
        match splice(&outline, &e.points) {
            Ok(o) => {
                let replaced = outline.len() + e.points.len() - o.len();
                out.push(Outcome::new(&e.id, "centreline", Status::Applied, format!("{} points in place of {replaced} of the outline's", e.points.len())));
                outline = o;
            }
            Err(m) => out.push(Outcome::new(&e.id, "centreline", Status::Failed, m)),
        }
    }
    outline
}

// ---- edges ----

/// The enabled `[[edge]]`s as the build's forced edges, with their ids
/// (see [`edge_outcomes`]); disabled ones are reported skipped.
pub fn forced_edges(edits: &Edits, out: &mut Vec<Outcome>) -> (Vec<build::ForcedEdge>, Vec<String>) {
    let mut forced = Vec::new();
    let mut ids = Vec::new();
    for e in &edits.edges {
        if !e.enabled {
            out.push(skipped(&e.id, "edge"));
            continue;
        }
        forced.push(build::ForcedEdge { left: e.side == Side::Left, points: e.points.iter().map(p).collect() });
        ids.push(e.id.clone());
    }
    (forced, ids)
}

/// The outcome of each forced edge from the stations it set (none: it
/// meets no cross-section).
pub fn edge_outcomes(edits: &Edits, ids: &[String], set: &[usize], out: &mut Vec<Outcome>) {
    for (id, &count) in ids.iter().zip(set) {
        let side = edits.edges.iter().find(|e| &e.id == id).map_or("?", |e| e.side.name());
        if count == 0 {
            out.push(Outcome::new(id, "edge", Status::Failed, format!("meets no station's cross-section on the {side} within {} m", build::FORCED_REACH)));
        } else {
            out.push(Outcome::new(id, "edge", Status::Applied, format!("the {side} edge at {count} stations")));
        }
    }
}

// ---- elevation ----

/// The enabled `[[elevation]]`s as the build applies them
/// (`build::Settings::elevation`); disabled ones are reported skipped.
pub fn elevation_edits(edits: &Edits, out: &mut Vec<Outcome>) -> Vec<elevation::Edit> {
    let mut list = Vec::new();
    for e in &edits.elevations {
        if !e.enabled {
            out.push(skipped(&e.id, "elevation"));
            continue;
        }
        list.push(elevation::Edit {
            id: e.id.clone(),
            what: if e.what == ElevationWhat::Height { elevation::What::Height } else { elevation::What::Bank },
            mode: if e.mode == ElevationMode::Set { elevation::Mode::Set } else { elevation::Mode::Shift },
            points: e.points.clone(),
            blend: e.blend,
            verge: e.verge.unwrap_or(elevation::DEFAULT_VERGE),
        });
    }
    list
}

/// Each applied elevation edit's outcome (`build::Built::elevation`).
pub fn elevation_outcomes(applied: &[elevation::Applied], out: &mut Vec<Outcome>) {
    for a in applied {
        let status = if a.result.is_ok() { Status::Applied } else { Status::Failed };
        out.push(Outcome::new(&a.id, "elevation", status, a.message()));
    }
}

// ---- stretches of the lap: kerbs and run-off ----

/// Where along the lap [m] the station nearest the grid point `g` is
/// (`origin`: the track frame's origin on the grid).
pub fn s_at(track: &Track, origin: P, g: &GridPoint) -> f64 {
    track.locate(Vec3::new(g[0] - origin.0, g[1] - origin.1, 0.0), None).s
}

/// How far beyond the asphalt edge a kerb edit's end may lie and still be
/// beside that leg of the lap [m].
pub const KERB_REACH: f64 = 8.0;
/// The same for a run-off edit's ends (the zone reaches far out).
pub const RUNOFF_REACH: f64 = 30.0;
/// Legs of the lap farther from a point than the nearest by this much are
/// not considered for it [m].
const LEG_SPREAD: f64 = 60.0;

/// One leg of the lap passing a point: where on the lap [m] (the nearest
/// centreline point of that leg), the point's offset from it (left +) and
/// distance from its centre, and the asphalt's half width there.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Leg {
    s: f64,
    offset: f64,
    dist: f64,
    half: f64,
}

/// The legs of the lap near `p` (track frame): the stations whose centre
/// is nearer to it than both neighbours' (one a leg; the nearest always),
/// at most [`LEG_SPREAD`] farther than the nearest.
fn legs(st: &[Station], length: f64, p: P) -> Vec<Leg> {
    let n = st.len();
    if n == 0 {
        return Vec::new();
    }
    let d: Vec<f64> = st.iter().map(|q| (p.0 - q.centre.x).hypot(p.1 - q.centre.y)).collect();
    let best = d.iter().copied().fold(f64::INFINITY, f64::min);
    let leg = |i: usize| {
        let q = &st[i];
        let (dx, dy) = (p.0 - q.centre.x, p.1 - q.centre.y);
        let along = dx * q.tangent.x + dy * q.tangent.y;
        Leg { s: (q.s + along).rem_euclid(length), offset: dx * q.left.x + dy * q.left.y, dist: d[i], half: q.half_width * q.bank.cos() }
    };
    let minimum = |i: usize| n == 1 || (d[i] <= d[(i + n - 1) % n] && d[i] < d[(i + 1) % n]);
    (0..n).filter(|&i| d[i] <= best + LEG_SPREAD && minimum(i)).map(leg).collect()
}

/// The legs of the lap passing near a track frame point (see [`legs`]):
/// (s, offset left +, distance from the centre) [m] each, nearest first.
pub fn legs_near(st: &[Station], length: f64, p: P) -> Vec<(f64, f64, f64)> {
    let mut v: Vec<(f64, f64, f64)> = legs(st, length, p).iter().map(|l| (l.s, l.offset, l.dist)).collect();
    v.sort_by(|a, b| a.2.total_cmp(&b.2));
    v
}

/// How far out to the edit's side a leg has the point [m] (left +, right
/// -, either for both); None for a name (no side).
fn lateral(l: &Leg, side: Option<Side>) -> Option<f64> {
    side.map(|s| match s {
        Side::Left => l.offset,
        Side::Right => -l.offset,
        Side::Both => l.offset.abs(),
    })
}

/// Whether the point lies on the edit's side of a leg, out to `reach`
/// beyond its edge (a name: within `reach` of the asphalt).
fn beside(l: &Leg, side: Option<Side>, reach: f64) -> bool {
    match lateral(l, side) {
        Some(x) => x > 0.0 && x <= l.half + reach,
        None => l.offset.abs() <= l.half + reach,
    }
}

/// How far the point is from where an edit's end should be [m]: the edge
/// on its side (kerbs and run-off start there) when it is beside the leg,
/// else (and for a name) the centreline.
fn misfit(l: &Leg, side: Option<Side>, beside: bool) -> f64 {
    match lateral(l, side) {
        Some(x) if beside => (x - l.half).abs(),
        _ => l.dist,
    }
}

/// The longest stretch [m] two ends `chord` metres apart plausibly cover
/// along the lap: three times the chord and 100 m, at most 3/4 of the lap.
fn plausible(chord: f64, length: f64) -> f64 {
    (3.0 * chord + 100.0).min(0.75 * length)
}

/// Where a stretch edit's ends `from` and `to` (track frame) go on the lap
/// (`st`: the stations, `length` the lap's) [m, from and to]. Each end
/// goes to a leg of the lap passing near it (in a hairpin both legs pass
/// near; the nearest centre may be the other's); the pair is chosen:
/// first with both ends on the edit's side of their legs (out to `reach`
/// beyond the edge; a name has no side: within `reach` of the asphalt),
/// then with `to` after `from` by a plausible length (no more than three
/// times their distance apart and 100 m), then with the ends nearest the
/// edge on that side (a name: the centreline), then nearest at all. Where
/// one leg passes (most places) each end goes to its nearest station, as
/// [`s_at`] does.
pub fn stretch_on(st: &[Station], length: f64, from: P, to: P, side: Option<Side>, reach: f64) -> (f64, f64) {
    let (a, b) = (legs(st, length, from), legs(st, length, to));
    let chord = dist(from, to);
    // (ends off their side, implausible span, misfit, distance): the least wins.
    type Key = (u8, u8, f64, f64);
    let better = |k: &Key, than: &Key| k.0.cmp(&than.0).then(k.1.cmp(&than.1)).then(k.2.total_cmp(&than.2)).then(k.3.total_cmp(&than.3)).is_lt();
    let mut best: Option<(Key, (f64, f64))> = None;
    for la in &a {
        for lb in &b {
            let (ba, bb) = (beside(la, side, reach), beside(lb, side, reach));
            let off = u8::from(!ba) + u8::from(!bb);
            let span = (lb.s - la.s).rem_euclid(length);
            let odd = u8::from(!(MIN_PIECE..=plausible(chord, length)).contains(&span));
            let key = (off, odd, misfit(la, side, ba) + misfit(lb, side, bb), la.dist + lb.dist);
            if best.as_ref().is_none_or(|(k, _)| better(&key, k)) {
                best = Some((key, (la.s, lb.s)));
            }
        }
    }
    best.map_or((0.0, 0.0), |(_, ends)| ends)
}

/// [`stretch_on`] for grid points on a built track (`origin`: the track
/// frame's on the grid).
pub fn stretch_s(track: &Track, origin: P, from: &GridPoint, to: &GridPoint, side: Option<Side>, reach: f64) -> (f64, f64) {
    let local = |g: &GridPoint| (g[0] - origin.0, g[1] - origin.1);
    stretch_on(track.stations(), track.length(), local(from), local(to), side, reach)
}

/// A lap position rounded to the track file's 0.1 m, in [0, length).
fn wrap(v: f64, length: f64) -> f64 {
    let r = (v.rem_euclid(length) * 10.0).round() / 10.0;
    if r >= length { 0.0 } else { r }
}

/// What is left of the stretch `entry` (from, to; `to` below `from` runs
/// across the line) on a lap of `length` once `cut` is taken out of it,
/// [`TRIM_GAP`] clear of it: None if they do not meet, else the pieces
/// left (none, one or two; pieces under [`MIN_PIECE`] dropped).
pub fn subtract(entry: (f64, f64), cut: (f64, f64), length: f64) -> Option<Vec<(f64, f64)>> {
    let span = (entry.1 - entry.0).rem_euclid(length);
    let cut_span = (cut.1 - cut.0).rem_euclid(length);
    // The cut relative to the entry's start, and the same a lap back.
    let c0 = (cut.0 - entry.0).rem_euclid(length);
    let holes = [(c0 - TRIM_GAP, c0 + cut_span + TRIM_GAP), (c0 - length - TRIM_GAP, c0 - length + cut_span + TRIM_GAP)];
    let mut pieces = vec![(0.0, span)];
    let mut touched = false;
    for (h0, h1) in holes {
        let mut next = Vec::new();
        for (a, b) in pieces {
            if h1 <= a || h0 >= b {
                next.push((a, b));
                continue;
            }
            touched = true;
            if h0 > a {
                next.push((a, h0));
            }
            if h1 < b {
                next.push((h1, b));
            }
        }
        pieces = next;
    }
    touched.then(|| pieces.into_iter().filter(|(a, b)| b - a >= MIN_PIECE).map(|(a, b)| (wrap(entry.0 + a, length), wrap(entry.0 + b, length))).collect())
}

/// A kerb or run-off zone: on one side, over a stretch of the lap.
pub trait Span: Clone {
    /// 0 right, 1 left.
    fn side(&self) -> usize;
    fn ends(&self) -> (f64, f64);
    fn set_ends(&mut self, from: f64, to: f64, length: f64);
}

impl Span for kerbs::Kerb {
    fn side(&self) -> usize {
        self.side
    }
    fn ends(&self) -> (f64, f64) {
        (self.from, self.to)
    }
    fn set_ends(&mut self, from: f64, to: f64, length: f64) {
        (self.from, self.to, self.length) = (from, to, (to - from).rem_euclid(length));
    }
}

impl Span for runoff::Zone {
    fn side(&self) -> usize {
        self.side
    }
    fn ends(&self) -> (f64, f64) {
        (self.from, self.to)
    }
    fn set_ends(&mut self, from: f64, to: f64, length: f64) {
        (self.from, self.to, self.length) = (from, to, (to - from).rem_euclid(length));
    }
}

/// A recipe's run-off zone, one side each (see [`split_both`]).
impl Span for RunoffDefinition {
    fn side(&self) -> usize {
        usize::from(self.side == RunoffSide::Left)
    }
    fn ends(&self) -> (f64, f64) {
        (self.from, self.to)
    }
    fn set_ends(&mut self, from: f64, to: f64, _length: f64) {
        (self.from, self.to) = (from, to);
    }
}

/// The recipe's zones with each on both sides made two, one a side.
pub fn split_both(zones: &[RunoffDefinition]) -> Vec<RunoffDefinition> {
    zones
        .iter()
        .flat_map(|z| match z.side {
            RunoffSide::Both => vec![RunoffDefinition { side: RunoffSide::Right, ..z.clone() }, RunoffDefinition { side: RunoffSide::Left, ..z.clone() }],
            _ => vec![z.clone()],
        })
        .collect()
}

/// Takes `cut` out of every entry on `side` (`replace`: what is left of an
/// entry either side stays, or the entry goes entirely); how many it
/// removed or trimmed.
pub fn cut<T: Span>(list: &mut Vec<T>, side: usize, cut: (f64, f64), length: f64, replace: Replace) -> usize {
    let mut touched = 0;
    let mut out = Vec::with_capacity(list.len() + 1);
    for e in list.drain(..) {
        if e.side() != side {
            out.push(e);
            continue;
        }
        match subtract(e.ends(), cut, length) {
            None => out.push(e),
            Some(pieces) => {
                touched += 1;
                if replace == Replace::Whole {
                    continue;
                }
                for (a, b) in pieces {
                    let mut piece = e.clone();
                    piece.set_ends(a, b, length);
                    out.push(piece);
                }
            }
        }
    }
    *list = out;
    touched
}

/// One stretch edit (kerb or run-off) as the build sees it.
struct Stretch<'a> {
    id: &'a str,
    enabled: bool,
    action: Action,
    side: Side,
    from: GridPoint,
    to: GridPoint,
    replace: Replace,
}

/// Applies stretch edits to `list`: `make(side, from, to, edit index)` is
/// the new entry for a set. Kept sorted by start and side.
fn stretches<T: Span>(list: &mut Vec<T>, edits: &[Stretch], what: &'static str, track: &Track, origin: P, out: &mut Vec<Outcome>, make: impl Fn(usize, f64, f64, usize) -> T) {
    let length = track.length();
    let reach = if what == "kerb" { KERB_REACH } else { RUNOFF_REACH };
    for (k, e) in edits.iter().enumerate() {
        if !e.enabled {
            out.push(skipped(e.id, what));
            continue;
        }
        let (from, to) = stretch_s(track, origin, &e.from, &e.to, Some(e.side), reach);
        let (from, to) = (wrap(from, length), wrap(to, length));
        let span = (to - from).rem_euclid(length);
        if span < MIN_PIECE {
            out.push(Outcome::new(e.id, what, Status::Failed, format!("from and to meet the lap at the same place (s = {from:.1} m)")));
            continue;
        }
        let mut touched = 0;
        for &side in sides(e.side) {
            touched += cut(list, side, (from, to), length, e.replace);
            if e.action == Action::Set {
                list.push(make(side, from, to, k));
            }
        }
        let verb = if e.action == Action::Set { "set" } else { "deleted" };
        let names = if what == "kerb" { "kerb(s)" } else { "zone(s)" };
        let done = if e.replace == Replace::Whole { "removed whole" } else { "removed or trimmed" };
        out.push(Outcome::new(e.id, what, Status::Applied, format!("{verb} on the {} from s = {from:.1} to {to:.1} m ({span:.0} m); {touched} {names} there {done}", e.side.name())));
    }
    list.sort_by(|a, b| a.ends().0.total_cmp(&b.ends().0).then(a.side().cmp(&b.side())));
}

fn kerb_stretches(edits: &[KerbEdit]) -> Vec<Stretch<'_>> {
    edits.iter().map(|e| Stretch { id: &e.id, enabled: e.enabled, action: e.action, side: e.side, from: e.from, to: e.to, replace: e.replace.unwrap_or_default() }).collect()
}

fn runoff_stretches(edits: &[RunoffEdit]) -> Vec<Stretch<'_>> {
    edits.iter().map(|e| Stretch { id: &e.id, enabled: e.enabled, action: e.action, side: e.side, from: e.from, to: e.to, replace: e.replace.unwrap_or_default() }).collect()
}

/// The `[[corner]]` names as outcomes for the report (kind `corner`, the
/// name as id): where each falls on the lap. The build is not changed.
pub fn corners(names: &[CornerName], track: &Track, origin: P, out: &mut Vec<Outcome>) {
    let length = track.length();
    for c in names {
        let (from, to) = stretch_s(track, origin, &c.from, &c.to, None, KERB_REACH);
        let (from, to) = (wrap(from, length), wrap(to, length));
        out.push(Outcome::new(&c.name, "corner", Status::Applied, format!("named from s = {from:.1} to {to:.1} m ({:.0} m)", (to - from).rem_euclid(length))));
    }
}

/// The kerbs with the `[[kerb]]` edits applied (`origin`: the track
/// frame's on the grid).
pub fn kerbs(list: &mut Vec<kerbs::Kerb>, edits: &[KerbEdit], track: &Track, origin: P, out: &mut Vec<Outcome>) {
    let length = track.length();
    stretches(list, &kerb_stretches(edits), "kerb", track, origin, out, |side, from, to, k| {
        let e = &edits[k];
        kerbs::Kerb {
            side,
            from,
            to,
            length: (to - from).rem_euclid(length),
            width: e.width,
            kind: if e.kind.as_deref() == Some("flat") { KerbKind::Flat } else { KerbKind::Raised },
            from_photo: false,
            inner: 0.0,
            color: [0; 3],
            stripe: 0.0,
            name: format!("{} {}", kerbs::HAND, e.id),
        }
    });
}

/// The generic rule's kerbs as a list (`rule`: per station [right,
/// left]), to edit where the recipe measures none.
pub fn curvature_kerbs(rule: &[[bool; 2]], length: f64) -> Vec<kerbs::Kerb> {
    let ds = length / rule.len().max(1) as f64;
    let mut list: Vec<kerbs::Kerb> = kerbs::curvature_runs(rule, ds)
        .into_iter()
        .map(|(side, from, to, len)| kerbs::Kerb { side, from: wrap(from, length), to: wrap(to, length), length: len, width: None, kind: KerbKind::Raised, from_photo: false, inner: 0.0, color: [0; 3], stripe: 0.0, name: "by curvature".into() })
        .collect();
    list.sort_by(|a, b| a.from.total_cmp(&b.from).then(a.side.cmp(&b.side)));
    list
}

fn surface(e: &RunoffEdit) -> RunoffSurface {
    if e.surface.as_deref() == Some("asphalt") { RunoffSurface::Asphalt } else { RunoffSurface::Gravel }
}

/// The run-off zones measured in the photo with the `[[runoff]]` edits
/// applied.
pub fn runoff_zones(list: &mut Vec<runoff::Zone>, edits: &[RunoffEdit], track: &Track, origin: P, out: &mut Vec<Outcome>) {
    let length = track.length();
    stretches(list, &runoff_stretches(edits), "runoff", track, origin, out, |side, from, to, k| {
        let e = &edits[k];
        let depth = e.depth.unwrap_or(1.0);
        runoff::Zone {
            side,
            from,
            to,
            length: (to - from).rem_euclid(length),
            surface: surface(e),
            depth,
            measured: depth,
            depth_range: (depth, depth),
            gravel_area: 0.0,
            paved_area: 0.0,
            ends: [0.0; 3],
            coverage: 1.0,
            name: format!("{} {}", kerbs::HAND, e.id),
        }
    });
}

/// The recipe's run-off zones with the `[[runoff]]` edits applied (zones on
/// both sides come out one a side).
pub fn runoff_definitions(zones: &[RunoffDefinition], edits: &[RunoffEdit], track: &Track, origin: P, out: &mut Vec<Outcome>) -> Vec<RunoffDefinition> {
    let mut list = split_both(zones);
    stretches(&mut list, &runoff_stretches(edits), "runoff", track, origin, out, |side, from, to, k| {
        let e = &edits[k];
        RunoffDefinition { surface: surface(e), side: if side == 1 { RunoffSide::Left } else { RunoffSide::Right }, from, to, depth: e.depth.unwrap_or(1.0) }
    });
    list
}

// ---- barriers and stands ----

/// A barrier kind by its snake_case name.
pub fn barrier_kind(name: &str) -> Option<BarrierKind> {
    Some(match name {
        "guard_rail" => BarrierKind::GuardRail,
        "tyre_wall" => BarrierKind::TyreWall,
        "wall" => BarrierKind::Wall,
        "pit_wall" => BarrierKind::PitWall,
        "catch_fence" => BarrierKind::CatchFence,
        "fence" => BarrierKind::Fence,
        _ => return None,
    })
}

/// The measured barriers with the `[[barrier]]` edits applied, in file
/// order (`origin`: the track frame's on the grid).
pub fn barriers(m: &mut barriers::Measured, edits: &[BarrierEdit], track: &Track, origin: P, out: &mut Vec<Outcome>) {
    let local = |g: &GridPoint| [g[0] - origin.0, g[1] - origin.1];
    for e in edits {
        if !e.enabled {
            out.push(skipped(&e.id, "barrier"));
            continue;
        }
        match e.action {
            BarrierAction::Add => {
                let Some(kind) = e.kind.as_deref().and_then(barrier_kind) else {
                    out.push(Outcome::new(&e.id, "barrier", Status::Failed, format!("unknown kind {:?}", e.kind)));
                    continue;
                };
                let points: Vec<[f64; 2]> = e.points.iter().map(local).collect();
                let len = barriers::length(&points);
                let note = e.note.as_deref().map_or(String::new(), |n| format!(": {n}"));
                barriers::add_hand(m, track, kind, points, format!("drawn by hand (edit {}){note}", e.id));
                out.push(Outcome::new(&e.id, "barrier", Status::Applied, format!("added a {} of {len:.0} m", barriers::kind_name(kind))));
            }
            BarrierAction::Delete => {
                let gone = barriers::delete_near(m, local(&e.points[0]), BARRIER_DELETE_RADIUS);
                if gone == 0 {
                    out.push(Outcome::new(&e.id, "barrier", Status::Failed, format!("no barrier within {BARRIER_DELETE_RADIUS} m of its point")));
                } else {
                    out.push(Outcome::new(&e.id, "barrier", Status::Applied, format!("deleted {gone} barrier piece(s) within {BARRIER_DELETE_RADIUS} m of its point")));
                }
            }
        }
    }
}

/// The recipe's stands with the `[[stand]]` edits added.
pub fn stands(defs: &mut Vec<stands::Def>, edits: &[StandEdit], out: &mut Vec<Outcome>) {
    for e in edits {
        if !e.enabled {
            out.push(skipped(&e.id, "stand"));
            continue;
        }
        let kind = if e.kind.as_deref() == Some("block") { stands::Kind::Block } else { stands::Kind::Grandstand };
        defs.push(stands::Def { name: e.name.clone(), kind, corners: e.corners.clone(), roof: e.roof, height: e.height });
        out.push(Outcome::new(&e.id, "stand", Status::Applied, format!("{:?} traced by hand, {} corners", e.name, e.corners.len())));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A square-ish loop 400 m round, counter-clockwise, a point a metre.
    fn square() -> Vec<P> {
        let mut o = Vec::new();
        for k in 0..100 {
            o.push((f64::from(k), 0.0));
        }
        for k in 0..100 {
            o.push((100.0, f64::from(k)));
        }
        for k in 0..100 {
            o.push((100.0 - f64::from(k), 100.0));
        }
        for k in 0..100 {
            o.push((0.0, 100.0 - f64::from(k)));
        }
        o
    }

    /// A drawn stretch replaces the outline between its ends' nearest
    /// points, in driving order; drawn backwards, or far off, it is refused.
    #[test]
    fn a_centreline_is_spliced_into_the_outline() {
        let o = square();
        // A bulge out from the first side, x 20 .. 40.
        let drawn = [[20.0, 0.0], [25.0, -5.0], [35.0, -5.0], [40.0, 0.0]];
        let s = splice(&o, &drawn).unwrap();
        assert_eq!(s.len(), o.len() - 21 + 4);
        assert_eq!(s[0], (20.0, 0.0));
        assert_eq!(s[3], (40.0, 0.0));
        assert_eq!(s[4], (41.0, 0.0));
        assert_eq!(*s.last().unwrap(), (19.0, 0.0));
        // Across the outline's first point.
        let s = splice(&o, &[[0.0, 95.0], [-3.0, 50.0], [-3.0, 0.0], [5.0, 0.0]]).unwrap();
        assert_eq!(s.len(), o.len() - 101 + 4);
        assert!(!s.contains(&(0.0, 0.0)) && s.contains(&(6.0, 0.0)) && s.contains(&(0.0, 96.0)));
        // Backwards, and too far.
        assert!(splice(&o, &[[40.0, 0.0], [30.0, -5.0], [20.0, 0.0]]).unwrap_err().contains("against the driving direction"));
        assert!(splice(&o, &[[20.0, -40.0], [40.0, 0.0]]).unwrap_err().contains("from the outline"));
    }

    /// Taking a stretch out of a kerb or zone leaves the ends either side
    /// (a gap clear of the cut), across the start line too.
    #[test]
    fn a_stretch_is_cut_out_of_kerbs_and_zones() {
        let len = 1000.0;
        // No overlap.
        assert_eq!(subtract((100.0, 200.0), (300.0, 400.0), len), None);
        // In the middle: two pieces.
        assert_eq!(subtract((100.0, 200.0), (140.0, 160.0), len), Some(vec![(100.0, 139.0), (161.0, 200.0)]));
        // Over the whole of it: none.
        assert_eq!(subtract((100.0, 200.0), (90.0, 210.0), len), Some(vec![]));
        // An entry across the line, cut across the line.
        assert_eq!(subtract((950.0, 50.0), (990.0, 10.0), len), Some(vec![(950.0, 989.0), (11.0, 50.0)]));
        // An entry across the line, cut at its end only, and from before
        // its start.
        assert_eq!(subtract((950.0, 50.0), (30.0, 80.0), len), Some(vec![(950.0, 29.0)]));
        assert_eq!(subtract((950.0, 50.0), (900.0, 960.0), len), Some(vec![(961.0, 50.0)]));
        // An entry cut across the line by a stretch that wraps.
        assert_eq!(subtract((10.0, 60.0), (980.0, 20.0), len), Some(vec![(21.0, 60.0)]));
        // A sliver under MIN_PIECE is dropped.
        assert_eq!(subtract((100.0, 200.0), (101.5, 200.0), len), Some(vec![]));
    }

    fn kerb(side: usize, from: f64, to: f64) -> kerbs::Kerb {
        kerbs::Kerb { side, from, to, length: 0.0, width: Some(1.0), kind: KerbKind::Raised, from_photo: true, inner: 0.0, color: [0; 3], stripe: 0.0, name: String::new() }
    }

    /// Set and delete on kerb lists: only the edit's side, overlaps trimmed,
    /// the list sorted; the result never overlaps on one side.
    #[test]
    fn kerbs_are_set_and_deleted_on_their_side() {
        let len = 1000.0;
        let mut list = vec![kerb(1, 950.0, 30.0), kerb(0, 960.0, 20.0), kerb(1, 100.0, 150.0)];
        // Delete the left across the line: the left kerb there loses its
        // middle, the right one stays.
        assert_eq!(cut(&mut list, 1, (990.0, 10.0), len, Replace::Overlapping), 1);
        let ends: Vec<(usize, f64, f64)> = list.iter().map(|k| (k.side, k.from, k.to)).collect();
        assert_eq!(ends, [(1, 950.0, 989.0), (1, 11.0, 30.0), (0, 960.0, 20.0), (1, 100.0, 150.0)]);
        // A set over the left's 120 .. 200: the old one trimmed, then the
        // new one; on the track's rule no station is on two.
        assert_eq!(cut(&mut list, 1, (120.0, 200.0), len, Replace::Overlapping), 1);
        list.push(kerb(1, 120.0, 200.0));
        list.sort_by(|a, b| a.from.total_cmp(&b.from).then(a.side.cmp(&b.side)));
        let ends: Vec<(usize, f64, f64)> = list.iter().map(|k| (k.side, k.from, k.to)).collect();
        assert_eq!(ends, [(1, 11.0, 30.0), (1, 100.0, 119.0), (1, 120.0, 200.0), (1, 950.0, 989.0), (0, 960.0, 20.0)]);
        for side in 0..2 {
            for s in (0..1000).map(f64::from) {
                let on = list.iter().filter(|k| k.side == side && (s - k.from).rem_euclid(len) <= (k.to - k.from).rem_euclid(len)).count();
                assert!(on <= 1, "side {side} at {s}: {on} kerbs");
            }
        }
        // Run-off from a recipe, on both sides, split one a side.
        let both = RunoffDefinition { surface: RunoffSurface::Gravel, side: RunoffSide::Both, from: 400.0, to: 500.0, depth: 10.0 };
        let mut zones = split_both(&[both]);
        assert_eq!(cut(&mut zones, 0, (450.0, 600.0), len, Replace::Overlapping), 1);
        assert_eq!(zones.iter().map(|z| (z.side, z.from, z.to)).collect::<Vec<_>>(), [(RunoffSide::Right, 400.0, 449.0), (RunoffSide::Left, 400.0, 500.0)]);
    }

    /// `replace = "whole"` removes every kerb on the side that the stretch
    /// meets, however far it reaches; the default trims and keeps the rest.
    #[test]
    fn replace_whole_removes_what_it_overlaps() {
        let len = 1000.0;
        let start = vec![kerb(1, 653.0, 693.0), kerb(1, 720.0, 760.0), kerb(0, 650.0, 700.0)];
        // The reviewer's case: a set over 672 .. 713 next to a kerb by
        // curvature over 653 .. 693. Trimmed: 653 .. 671 is left over.
        let mut trimmed = start.clone();
        assert_eq!(cut(&mut trimmed, 1, (672.0, 713.0), len, Replace::Overlapping), 1);
        assert_eq!(trimmed.iter().map(|k| (k.side, k.from, k.to)).collect::<Vec<_>>(), [(1, 653.0, 671.0), (1, 720.0, 760.0), (0, 650.0, 700.0)]);
        // Whole: it goes; the kerb beyond the stretch (and its 1 m) and
        // the other side's stay.
        let mut whole = start;
        assert_eq!(cut(&mut whole, 1, (672.0, 713.0), len, Replace::Whole), 1);
        assert_eq!(whole.iter().map(|k| (k.side, k.from, k.to)).collect::<Vec<_>>(), [(1, 720.0, 760.0), (0, 650.0, 700.0)]);
        // Across the start line too.
        let mut wrap = vec![kerb(0, 950.0, 40.0), kerb(0, 100.0, 120.0)];
        assert_eq!(cut(&mut wrap, 0, (20.0, 60.0), len, Replace::Whole), 1);
        assert_eq!(wrap.iter().map(|k| (k.from, k.to)).collect::<Vec<_>>(), [(100.0, 120.0)]);
    }

    /// A station every metre along a closed polyline, its half width from
    /// `half(x, y)` (driving along `pts` in order).
    fn stations_along(pts: &[P], half: impl Fn(f64, f64) -> f64) -> (Vec<Station>, f64) {
        let mut out = Vec::new();
        let mut s = 0.0;
        for k in 0..pts.len() {
            let (a, b) = (pts[k], pts[(k + 1) % pts.len()]);
            let seg = dist(a, b);
            let (tx, ty) = ((b.0 - a.0) / seg, (b.1 - a.1) / seg);
            let steps = seg.round().max(1.0) as usize;
            for j in 0..steps {
                let f = j as f64 / steps as f64;
                let (x, y) = (a.0 + f * (b.0 - a.0), a.1 + f * (b.1 - a.1));
                out.push(Station {
                    s: s + f * seg,
                    centre: Vec3::new(x, y, 0.0),
                    tangent: Vec3::new(tx, ty, 0.0),
                    left: Vec3::new(-ty, tx, 0.0),
                    bank: 0.0,
                    curvature: 0.0,
                    half_width: half(x, y),
                    profile: [0.0; apex_track::PROFILE_KNOTS],
                });
            }
            s += seg;
        }
        (out, s)
    }

    /// A hairpin lap, clockwise: up leg A (x = 0, 3 m half width) from y = 0
    /// to 100, round the top (radius 7) and down leg B (x = 14, 8 m half
    /// width: its asphalt from x = 6 to 22), round the bottom. Between the
    /// legs a grass island from x = 3 to 6, its middle nearer A's centre
    /// than B's: there the nearest centreline is the wrong leg's.
    fn hairpin() -> (Vec<Station>, f64) {
        let mut pts: Vec<P> = (0..100).map(|y| (0.0, f64::from(y))).collect();
        pts.extend((0..22).map(|k| {
            let a = std::f64::consts::PI * (1.0 - f64::from(k) / 22.0);
            (7.0 + 7.0 * a.cos(), 100.0 + 7.0 * a.sin())
        }));
        pts.extend((0..100).map(|y| (14.0, 100.0 - f64::from(y))));
        pts.extend((0..22).map(|k| {
            let a = -std::f64::consts::PI * f64::from(k) / 22.0;
            (7.0 + 7.0 * a.cos(), 7.0 * a.sin())
        }));
        stations_along(&pts, |x, _| if x < 1.0 { 3.0 } else if x > 13.0 { 8.0 } else { 5.0 })
    }

    /// The nearest station's s, as the importer took it before (`s_at`).
    fn nearest_s(st: &[Station], length: f64, p: P) -> f64 {
        let q = st.iter().min_by(|a, b| (a.centre.x - p.0).hypot(a.centre.y - p.1).total_cmp(&(b.centre.x - p.0).hypot(b.centre.y - p.1))).unwrap();
        (q.s + (p.0 - q.centre.x) * q.tangent.x + (p.1 - q.centre.y) * q.tangent.y).rem_euclid(length)
    }

    /// Where B's s is at height y (B runs down from y = 100).
    fn b_at(st: &[Station], y: f64) -> f64 {
        st.iter().find(|q| q.centre.x == 14.0 && (q.centre.y - y).abs() < 0.5).unwrap().s
    }

    /// In a hairpin, a kerb edit's ends go to the leg they are beside on
    /// the edit's side, not to the nearest centreline (the other leg's).
    #[test]
    fn stretch_ends_in_a_hairpin_go_to_their_own_leg() {
        let (st, len) = hairpin();
        // B's inside (right) kerb, 0.5 m beyond its edge (x = 6), y 60 down
        // to 20: the nearest centres are A's (5.5 m against 8.5 m).
        let (from, to) = ((5.5, 60.0), (5.5, 20.0));
        let (a0, a1) = (nearest_s(&st, len, from), nearest_s(&st, len, to));
        assert!((a0 - 60.0).abs() < 1.0 && (a1 - 20.0).abs() < 1.0, "the old rule: A, backwards ({a0}, {a1})");
        let (s0, s1) = stretch_on(&st, len, from, to, Some(Side::Right), KERB_REACH);
        assert!((s0 - b_at(&st, 60.0)).abs() < 1.0 && (s1 - b_at(&st, 20.0)).abs() < 1.0, "{s0} {s1}");
        assert!(((s1 - s0).rem_euclid(len) - 40.0).abs() < 1.0);
    }

    /// A kerb round the island's tip, from A's inside edge to B's: both
    /// ends' nearest centre is A's (the old rule met the lap at one place
    /// and failed); the stretch goes round the top, as drawn.
    #[test]
    fn a_kerb_round_the_tip_runs_on_to_the_other_leg() {
        let (st, len) = hairpin();
        let (from, to) = ((3.4, 92.0), (5.6, 92.0));
        assert!((nearest_s(&st, len, from) - nearest_s(&st, len, to)).abs() < 1.0);
        let (s0, s1) = stretch_on(&st, len, from, to, Some(Side::Right), KERB_REACH);
        assert!((s0 - 92.0).abs() < 1.0, "{s0}");
        assert!((s1 - b_at(&st, 92.0)).abs() < 1.0, "{s1}");
        let span = (s1 - s0).rem_euclid(len);
        assert!(span > 30.0 && span < 45.0, "{span}");
    }

    /// Where one leg passes (a straight, the outside of the hairpin), each
    /// end goes to its nearest station, as before, whatever the side.
    #[test]
    fn stretch_ends_on_one_leg_are_the_nearest() {
        let (st, len) = hairpin();
        for (p, q, side) in [((-3.5, 30.0), (-3.5, 70.0), Side::Left), ((22.6, 80.0), (22.6, 30.0), Side::Left), ((-3.2, 50.0), (22.4, 50.0), Side::Both)] {
            let (s0, s1) = stretch_on(&st, len, p, q, Some(side), KERB_REACH);
            assert!((s0 - nearest_s(&st, len, p)).abs() < 1e-9 && (s1 - nearest_s(&st, len, q)).abs() < 1e-9, "{p:?} {q:?}: {s0} {s1}");
        }
        // A corner's name (no side) by the centreline.
        let (s0, s1) = stretch_on(&st, len, (0.5, 90.0), (13.5, 90.0), None, KERB_REACH);
        assert!((s0 - 90.0).abs() < 1.0 && (s1 - b_at(&st, 90.0)).abs() < 1.0, "{s0} {s1}");
    }

    /// A barrier delete removes what passes within 2 m of its point, by a
    /// vertex or along a segment, and nothing else.
    #[test]
    fn barriers_are_deleted_near_their_point() {
        let b = |points: Vec<[f64; 2]>| barriers::Barrier { kind: BarrierKind::Wall, points, solid: true, check: 0 };
        let mut m = barriers::Measured {
            barriers: vec![b(vec![[0.0, 0.0], [100.0, 0.0]]), b(vec![[0.0, 10.0], [100.0, 10.0]]), b(vec![[50.0, 1.5], [50.0, 5.0]])],
            checks: Vec::new(),
            report: Vec::new(),
        };
        // On the first's segment (no vertex near), and the third's end.
        assert_eq!(barriers::delete_near(&mut m, [50.0, 1.0], BARRIER_DELETE_RADIUS), 2);
        assert_eq!(m.barriers.len(), 1);
        assert_eq!(m.barriers[0].points[0], [0.0, 10.0]);
        assert_eq!(barriers::delete_near(&mut m, [50.0, 5.0], BARRIER_DELETE_RADIUS), 0);
    }
}
