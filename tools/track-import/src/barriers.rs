//! The barriers round an imported track (APE-357): OpenStreetMap's
//! barrier ways checked against the LiDAR surface model (DSM), the
//! barriers it shows that the map leaves out, and which of them a car can
//! reach.
//!
//! - **Ridges:** where the surface stands 0.35-2.5 m above the ground
//!   (DSM minus DTM, 0.5 m pixels) with bare ground within 2 m on both
//!   sides along some direction: something narrow standing up. A wall, a
//!   guard rail or a stack of tyres is one; a building, a wood, a parked
//!   lorry is not (too tall or too wide). The DSM's 0.5 m cells average a
//!   0.3 m rail with the ground beside it, so rails and tyre walls read
//!   0.4-0.9 m and come and go along their length; mesh fences mostly do
//!   not show at all (only their posts).
//! - **Mapped barriers** within [`REACH`] of the asphalt are walked every
//!   metre, looking across them up to [`SEARCH`] either side for the
//!   nearest ridge: **present** where at least [`PRESENT_SHARE`] of the
//!   metres have one within [`PRESENT_WITHIN`]; **moved** where most have
//!   one further off, by much the same distance (the way is moved onto
//!   it); **missing** otherwise.
//! - **Kinds**, from the tags: `guard_rail` (and `fence` with
//!   `fence_type=guard_rail`) a guard rail; `guard_rail` with
//!   `material=tyres` and `tyres` a tyre wall; `wall` a concrete wall, the
//!   pit wall where the way says so; `fence` a debris (catch) fence within
//!   [`CATCH_FENCE_REACH`] of the asphalt, a plain fence beyond;
//!   `barrier=yes` (unknown) kept only where the DSM shows it.
//! - **Found:** the lap is walked every metre, out from each asphalt edge
//!   to [`REACH`], for ridges; ridges at much the same offset from one
//!   station to the next are chained into lines. Runs of at least
//!   [`FOUND_MIN`] that no mapped barrier is within [`MAPPED_NEAR`] of are
//!   added: the pit wall where they stand between the lap and the pit
//!   lane, a tyre wall where the ridge is wider than [`TYRES_WIDE`], a
//!   concrete wall where it stands [`WALL_HIGH`] or more, else a guard
//!   rail.
//! - **Solid** where a car leaving the track can reach it: within
//!   [`REACH`] of the asphalt's edge, with no other barrier (but a plain
//!   fence) between it and the nearest edge. A fence behind a guard rail,
//!   or anything out in the dunes, is drawn but not hit.
//!
//! Everything in the track's frame (x east, y north from the start line).

use crate::geotiff::{Photo, Raster};
use crate::osm::Way;
use apex_core::math::Vec3;
use apex_track::Track;
use apex_track::scenery::BarrierKind;
use std::collections::HashMap;
use std::fmt::Write as _;

/// Barriers further than this from the asphalt's edge are not checked,
/// found or solid [m].
pub const REACH: f64 = 60.0;
/// A ridge stands this high above the ground [m] (lower: grass, kerbs;
/// higher: buildings, trees, lorries).
const RIDGE_LOW: f64 = 0.35;
const RIDGE_HIGH: f64 = 2.5;
/// Bare ground is under this [m]; a ridge has it within this many pixels
/// either side along some direction.
const GROUND: f64 = 0.2;
const RIDGE_HALF: isize = 4;
/// Across a mapped barrier: its profile out to this either side [m], each
/// metre's heights clipped to `PROFILE_CLIP` [m]; seen where the profile's
/// peak stands `PROMINENCE` over its median [m], present where the peak
/// is within `PRESENT_WITHIN` of the way [m], moved where further.
const SEARCH: f64 = 4.0;
const PROFILE_CLIP: f64 = 1.5;
const PROMINENCE: f64 = 0.15;
const PRESENT_WITHIN: f64 = 1.0;
/// A mapped debris fence whose ridge stands out this much [m] stands on a
/// guard rail (OpenStreetMap's note at Zandvoort: "mostly guard rail with
/// a mesh fence above"), this much on a concrete wall.
const RAIL_UNDER: f64 = 0.25;
const WALL_UNDER: f64 = 0.45;
/// Fences within this of the asphalt are debris fences [m].
const CATCH_FENCE_REACH: f64 = 40.0;
/// Chaining ridges: offset change between stations and the longest gap
/// [m]; lines shorter than `FOUND_MIN`, or with ridges on less than
/// `FOUND_FILL` of their length, are noise.
const CHAIN_STEP: f64 = 0.6;
const CHAIN_GAP: f64 = 8.0;
const FOUND_MIN: f64 = 20.0;
const FOUND_FILL: f64 = 0.5;
/// A found line is mapped already where a mapped barrier is within this
/// [m].
const MAPPED_NEAR: f64 = 2.5;
/// Kinds of found lines: a ridge wider than `TYRES_WIDE` is a tyre wall;
/// one at least `WALL_HIGH` high a concrete wall [m].
const TYRES_WIDE: f64 = 1.4;
const WALL_HIGH: f64 = 0.85;
/// A barrier within this of the asphalt edge's far side of the kerb strip
/// (or up to `PUSH_IN` onto the asphalt) stands this far beyond the kerb
/// strip [m].
const CLEAR: f64 = 0.3;
const PUSH_IN: f64 = 2.0;
/// Barriers coming this near the asphalt's edge are checked for it [m]
/// (beyond the widest kerb strip and its clearance).
const NEAR_EDGE: f64 = 5.0;
/// Solid and loose runs shorter than this go with their neighbours [m].
const MIN_RUN: f64 = 4.0;

/// What the barriers are measured from.
pub struct Inputs<'a> {
    pub dtm: &'a Raster,
    pub dsm: &'a Raster,
    pub features: &'a [Way],
    /// Grid easting and northing of the track frame's origin [m].
    pub origin: (f64, f64),
    pub track: &'a Track,
    pub to_grid: crate::scenery::ToGrid<'a>,
}

/// How a mapped barrier compares with the DSM.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Status {
    Present,
    Moved,
    Missing,
    /// Not mapped: found in the DSM.
    Found,
    /// Further than [`REACH`] from the track: not checked.
    Far,
    /// Drawn by hand (the edits file's `[[barrier]]`, APE-413): not checked.
    Hand,
}

impl Status {
    pub fn name(self) -> &'static str {
        match self {
            Self::Present => "present",
            Self::Moved => "moved",
            Self::Missing => "missing",
            Self::Found => "found",
            Self::Far => "far",
            Self::Hand => "hand",
        }
    }
}

/// A barrier drawn by hand along `points` (track frame), solid, with its
/// check (`tags`: what it is, for the scenery file's note).
pub fn add_hand(m: &mut Measured, track: &Track, kind: BarrierKind, points: Vec<[f64; 2]>, tags: String) {
    let mut hint = None;
    let (mut from_edge, mut at, mut left) = (f64::MAX, 0usize, false);
    for (p, _) in &resample(&points, 1.0) {
        let (k, d, l) = beside(track, p[0], p[1], hint);
        hint = Some(k);
        if d < from_edge {
            (from_edge, at, left) = (d, k, l);
        }
    }
    let len = length(&points);
    let s = track.stations().get(at).map_or(0.0, |st| st.s);
    m.checks.push(Check { way: None, tags, kind: Some(kind), length: len, from_edge, s, left, status: Status::Hand, shift: 0.0, prominence: 0.0, height: f64::NAN, on_fence: false, solid: len });
    m.barriers.push(Barrier { kind, points, solid: true, check: m.checks.len() - 1 });
}

/// Removes every barrier with a vertex or a segment within `radius` of `p`
/// (track frame); how many.
pub fn delete_near(m: &mut Measured, p: [f64; 2], radius: f64) -> usize {
    let near = |b: &Barrier| {
        b.points.iter().any(|q| (q[0] - p[0]).hypot(q[1] - p[1]) <= radius)
            || b.points.windows(2).any(|w| {
                let (a, c) = (w[0], w[1]);
                let (dx, dy) = (c[0] - a[0], c[1] - a[1]);
                let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy).max(1e-12)).clamp(0.0, 1.0);
                (a[0] + t * dx - p[0]).hypot(a[1] + t * dy - p[1]) <= radius
            })
    };
    let before = m.barriers.len();
    m.barriers.retain(|b| !near(b));
    before - m.barriers.len()
}

/// One barrier for the scenery file.
#[derive(Debug, Clone)]
pub struct Barrier {
    pub kind: BarrierKind,
    pub points: Vec<[f64; 2]>,
    /// A car leaving the track can hit it (before the reach is worked
    /// out: whether it may be: not a fence on a rail).
    pub solid: bool,
    /// The check it comes from (index into [`Measured::checks`]).
    pub check: usize,
}

/// The check of one mapped way (or one found line).
#[derive(Debug, Clone)]
pub struct Check {
    pub way: Option<u64>,
    pub tags: String,
    pub kind: Option<BarrierKind>,
    pub length: f64,
    /// Nearest distance beyond the asphalt's edge [m], where along the lap
    /// [m] and on which side.
    pub from_edge: f64,
    pub s: f64,
    pub left: bool,
    pub status: Status,
    /// The DSM's profile across it (`profile`): its peak's offset [m, +
    /// left of the way], how far the peak stands out [m], and the top
    /// there [m].
    pub shift: f64,
    pub prominence: f64,
    pub height: f64,
    /// A debris fence standing on the kind's barrier.
    pub on_fence: bool,
    /// Solid metres of it in the scenery.
    pub solid: f64,
}

/// The result.
pub struct Measured {
    pub barriers: Vec<Barrier>,
    pub checks: Vec<Check>,
    pub report: Vec<String>,
}

/// The surface's height above the ground, and the ridges, on the DSM's
/// pixels over the track and `REACH` round it.
struct Ridges {
    x0: f64,
    y1: f64,
    px: f64,
    cols: usize,
    rows: usize,
    h: Vec<f32>,
    ridge: Vec<bool>,
}

impl Ridges {
    fn new(i: &Inputs) -> Self {
        let st = i.track.stations();
        let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
        for s in st {
            lo = [lo[0].min(s.centre.x), lo[1].min(s.centre.y)];
            hi = [hi[0].max(s.centre.x), hi[1].max(s.centre.y)];
        }
        let m = REACH + 30.0;
        // On the DSM's own pixels.
        let px = i.dsm.pixel.0;
        let snap = |v: f64, o: f64| ((v - o) / px).floor() * px + o;
        let x0 = snap(lo[0] - m + i.origin.0, i.dsm.origin.0) - i.origin.0;
        let y1 = snap(hi[1] + m + i.origin.1, i.dsm.origin.1) - i.origin.1;
        let cols = ((hi[0] - lo[0] + 2.0 * m) / px).ceil() as usize;
        let rows = ((hi[1] - lo[1] + 2.0 * m) / px).ceil() as usize;
        let mut h = vec![f32::NAN; cols * rows];
        for r in 0..rows {
            for c in 0..cols {
                let (x, y) = (x0 + (c as f64 + 0.5) * px, y1 - (r as f64 + 0.5) * px);
                if let Some(v) = above(i, x, y) {
                    h[r * cols + c] = v as f32;
                }
            }
        }
        let at = |c: isize, r: isize| -> f32 {
            if c < 0 || r < 0 || c as usize >= cols || r as usize >= rows { f32::NAN } else { h[r as usize * cols + c as usize] }
        };
        let ground = |v: f32| v.is_finite() && f64::from(v) <= GROUND;
        let mut ridge = vec![false; cols * rows];
        for r in 0..rows as isize {
            for c in 0..cols as isize {
                let v = f64::from(at(c, r));
                if !(RIDGE_LOW..=RIDGE_HIGH).contains(&v) {
                    continue;
                }
                ridge[r as usize * cols + c as usize] = [(1, 0), (0, 1), (1, 1), (1, -1)].iter().any(|&(dc, dr)| {
                    (1..=RIDGE_HALF).any(|k| ground(at(c + k * dc, r + k * dr))) && (1..=RIDGE_HALF).any(|k| ground(at(c - k * dc, r - k * dr)))
                });
            }
        }
        Self { x0, y1, px, cols, rows, h, ridge }
    }

    fn cell(&self, x: f64, y: f64) -> Option<usize> {
        let (c, r) = (((x - self.x0) / self.px).floor(), ((self.y1 - y) / self.px).floor());
        (c >= 0.0 && r >= 0.0 && (c as usize) < self.cols && (r as usize) < self.rows).then(|| r as usize * self.cols + c as usize)
    }
    fn is_ridge(&self, x: f64, y: f64) -> bool {
        self.cell(x, y).is_some_and(|k| self.ridge[k])
    }
    fn height(&self, x: f64, y: f64) -> f64 {
        self.cell(x, y).map_or(f64::NAN, |k| f64::from(self.h[k]))
    }
}

/// The surface's height above the ground at (x, y), track frame: the
/// DSM's pixel there minus the DTM's.
fn above(i: &Inputs, x: f64, y: f64) -> Option<f64> {
    let (e, n) = (x + i.origin.0, y + i.origin.1);
    let px = |r: &Raster| r.at(((e - r.origin.0) / r.pixel.0).floor() as isize, ((r.origin.1 - n) / r.pixel.1).floor() as isize);
    Some(px(i.dsm)? - px(i.dtm)?)
}

/// Where a point is beside the lap: station, horizontal distance beyond
/// that side's asphalt edge [m] (negative: on the asphalt), and whether
/// it is on the left.
fn beside(track: &Track, x: f64, y: f64, hint: Option<usize>) -> (usize, f64, bool) {
    let loc = track.locate(Vec3::new(x, y, 0.0), hint);
    let st = track.stations()[loc.index];
    (loc.index, loc.offset.abs() - st.half_width * st.bank.cos(), loc.offset > 0.0)
}

/// Points every `step` along a polyline (and its last point), with the
/// unit direction there.
fn resample(pts: &[[f64; 2]], step: f64) -> Vec<([f64; 2], [f64; 2])> {
    let mut out = Vec::new();
    let mut carry = 0.0;
    for w in pts.windows(2) {
        let (a, b) = (w[0], w[1]);
        let l = (b[0] - a[0]).hypot(b[1] - a[1]);
        if l < 1e-9 {
            continue;
        }
        let u = [(b[0] - a[0]) / l, (b[1] - a[1]) / l];
        let mut t = carry;
        while t < l {
            out.push(([a[0] + u[0] * t, a[1] + u[1] * t], u));
            t += step;
        }
        carry = t - l;
    }
    if let (Some(&last), Some(&(p, u))) = (pts.last(), out.last())
        && (last[0] - p[0]).hypot(last[1] - p[1]) > 1e-6
    {
        out.push((last, u));
    }
    out
}

pub fn length(p: &[[f64; 2]]) -> f64 {
    p.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum()
}

fn median(mut v: Vec<f64>) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

/// The kind a mapped barrier way is (None: not a barrier we build;
/// `Some(None)`: a barrier of unknown kind).
fn mapped_kind(w: &Way, catch_fence: bool) -> Option<Option<BarrierKind>> {
    let pit = ["description", "name", "note"].iter().any(|k| w.tag(k).is_some_and(|v| v.to_lowercase().replace(' ', "").contains("pitwall")));
    Some(Some(match w.tag("barrier")? {
        "guard_rail" if w.tag("material") == Some("tyres") => BarrierKind::TyreWall,
        "guard_rail" => BarrierKind::GuardRail,
        "tyres" => BarrierKind::TyreWall,
        "fence" | "wire_fence" | "chain_link" if w.tag("fence_type") == Some("guard_rail") => BarrierKind::GuardRail,
        "fence" | "wire_fence" | "chain_link" if catch_fence => BarrierKind::CatchFence,
        "fence" | "wire_fence" | "chain_link" => BarrierKind::Fence,
        "wall" | "retaining_wall" | "jersey_barrier" | "concrete_barrier" if pit => BarrierKind::PitWall,
        "wall" | "retaining_wall" | "jersey_barrier" | "concrete_barrier" => BarrierKind::Wall,
        "yes" => return Some(None),
        _ => return None,
    }))
}

/// Across a barrier, averaged along it: the surface's height above the
/// ground (each metre's clipped to `PROFILE_CLIP`, so a tree or a lorry
/// does not swamp it) every 0.25 m out to `SEARCH` either side. Returns
/// the offset of its peak [m, + left of the way's direction], how far the
/// peak stands above the profile's median [m], and the 90th percentile of
/// the metres' highest surface within 0.5 m of the peak [m].
fn profile(g: &Ridges, samples: &[([f64; 2], [f64; 2])]) -> (f64, f64, f64) {
    let k = (SEARCH / 0.25) as i32;
    let at = |p: [f64; 2], u: [f64; 2], j: i32| {
        let t = f64::from(j) * 0.25;
        g.height(p[0] - u[1] * t, p[1] + u[0] * t)
    };
    let mut sum = vec![0.0; (2 * k + 1) as usize];
    let mut cnt = vec![0usize; (2 * k + 1) as usize];
    for &(p, u) in samples {
        for j in -k..=k {
            let h = at(p, u, j);
            if h.is_finite() {
                sum[(j + k) as usize] += h.clamp(0.0, PROFILE_CLIP);
                cnt[(j + k) as usize] += 1;
            }
        }
    }
    let mean: Vec<f64> = sum.iter().zip(&cnt).map(|(s, &c)| if c > 0 { s / c as f64 } else { f64::NAN }).collect();
    let bg = median(mean.iter().copied().filter(|v| v.is_finite()).collect());
    // The peak; between equal ones the nearest the way.
    let Some(jp) = (-k..=k).filter(|&j| mean[(j + k) as usize].is_finite()).max_by(|&a, &b| mean[(a + k) as usize].total_cmp(&mean[(b + k) as usize]).then(b.abs().cmp(&a.abs()))) else {
        return (0.0, 0.0, f64::NAN);
    };
    let tops: Vec<f64> = samples.iter().map(|&(p, u)| (jp - 2..=jp + 2).map(|j| at(p, u, j)).filter(|v| v.is_finite()).fold(0.0, f64::max)).collect();
    let mut tops = tops;
    tops.sort_by(f64::total_cmp);
    let h90 = tops.get((0.9 * (tops.len().max(1) - 1) as f64) as usize).copied().unwrap_or(f64::NAN);
    (f64::from(jp) * 0.25, mean[(jp + k) as usize] - bg, h90)
}

/// A ridge crossed walking out from the asphalt: offset of its middle from
/// the edge [m], its width [m] and top [m].
#[derive(Debug, Clone, Copy)]
struct Crossing {
    out: f64,
    width: f64,
    top: f64,
}

/// One line of ridges chained along the lap on one side.
#[derive(Debug, Clone, Default)]
struct Line {
    left: bool,
    /// (station, crossing).
    hits: Vec<(usize, Crossing)>,
}

/// `find`: add the barriers the DSM shows that are not mapped.
pub fn measure(i: &Inputs, find: bool) -> Measured {
    let track = i.track;
    let st = track.stations();
    let n = st.len();
    let ds = track.length() / n as f64;
    let g = Ridges::new(i);
    let mut report = Vec::new();
    report.push(format!(
        "barriers: DSM ridges ({RIDGE_LOW}-{RIDGE_HIGH} m above the ground, narrow) on {:.1} % of the {} x {} pixels round the track",
        100.0 * g.ridge.iter().filter(|&&r| r).count() as f64 / g.ridge.len().max(1) as f64,
        g.cols,
        g.rows
    ));
    let to_local = |p: &(f64, f64)| {
        let (e, n) = (i.to_grid)(p);
        [e - i.origin.0, n - i.origin.1]
    };

    // Mapped barriers: kinds and the check.
    let mut barriers: Vec<Barrier> = Vec::new();
    let mut checks: Vec<Check> = Vec::new();
    for w in i.features {
        let Some(tag) = w.tag("barrier") else { continue };
        let pts: Vec<[f64; 2]> = w.points.iter().map(to_local).collect();
        if pts.len() < 2 {
            continue;
        }
        // Nearest to the asphalt, along the way every metre.
        let samples = resample(&pts, 1.0);
        let mut hint = None;
        let (mut from_edge, mut at, mut left) = (f64::MAX, 0usize, false);
        for (p, _) in &samples {
            let (k, d, l) = beside(track, p[0], p[1], hint);
            hint = Some(k);
            if d < from_edge {
                (from_edge, at, left) = (d, k, l);
            }
        }
        let Some(kind) = mapped_kind(w, from_edge < CATCH_FENCE_REACH) else { continue };
        let tags = format!(
            "{tag}{}",
            [("material", "material"), ("fence_type", "type"), ("description", "")]
                .iter()
                .filter_map(|(k, name)| w.tag(k).map(|v| if name.is_empty() { format!(" \"{v}\"") } else { format!(" {name}={v}") }))
                .collect::<String>()
        );
        let mut check = Check { way: Some(w.id), tags, kind, length: length(&pts), from_edge, s: st[at].s, left, status: Status::Far, shift: 0.0, prominence: 0.0, height: f64::NAN, on_fence: false, solid: 0.0 };
        if from_edge < REACH {
            let (t, prominence, height) = profile(&g, &samples);
            (check.shift, check.prominence, check.height) = (t, prominence, height);
            check.status = if prominence < PROMINENCE {
                Status::Missing
            } else if t.abs() <= PRESENT_WITHIN {
                Status::Present
            } else {
                Status::Moved
            };
        }
        // Of unknown kind: only where the DSM shows it, by its height.
        check.kind = kind.or_else(|| matches!(check.status, Status::Present | Status::Moved).then(|| if check.height >= WALL_HIGH { BarrierKind::Wall } else { BarrierKind::GuardRail }));
        if let Some(kind) = check.kind {
            barriers.push(Barrier { kind, points: pts, solid: true, check: checks.len() });
        }
        checks.push(check);
    }
    // Moved: across onto the ridge, unless another mapped barrier stands
    // there (tyres in front of a fence: the ridge is both, they stay).
    let originals = SegGrid::new(&barriers.iter().map(|b| b.points.clone()).collect::<Vec<_>>(), 10.0);
    for (bi, b) in barriers.iter_mut().enumerate() {
        let c = &mut checks[b.check];
        if c.status != Status::Moved {
            continue;
        }
        let q = b.points.clone();
        let moved: Vec<[f64; 2]> = (0..q.len())
            .map(|k| {
                // Along the normal of the chord through its neighbours.
                let (a, e) = (q[k.saturating_sub(1)], q[(k + 1).min(q.len() - 1)]);
                let l = (e[0] - a[0]).hypot(e[1] - a[1]).max(1e-9);
                [q[k][0] - (e[1] - a[1]) / l * c.shift, q[k][1] + (e[0] - a[0]) / l * c.shift]
            })
            .collect();
        let samples = resample(&moved, 1.0);
        let taken = samples.iter().filter(|(p, _)| originals.nearest_but(*p, PRESENT_WITHIN + 0.5, bi).is_some()).count();
        if 2 * taken > samples.len() {
            // Its ridge is the neighbour's, beside it: both stand.
            c.status = Status::Present;
        } else {
            b.points = moved;
        }
    }
    // Off the asphalt: where a barrier runs along the edge, on the kerbs
    // or up to `PUSH_IN` onto the track's asphalt (the photo's edge and
    // OpenStreetMap's line disagree by a metre or so), it stands `CLEAR`
    // beyond the kerb strip instead. Deeper in (where a fence crosses the
    // track's ends) the sim cuts it.
    let mut pushed = 0;
    for b in &mut barriers {
        let mut hint = None;
        let near = resample(&b.points, 2.0).iter().any(|(p, _)| {
            let (k, d, _) = beside(track, p[0], p[1], hint);
            hint = Some(k);
            d < NEAR_EDGE
        });
        if !near {
            continue;
        }
        let mut hint = None;
        let mut moved = false;
        b.points = resample(&b.points, 2.0)
            .into_iter()
            .map(|(p, _)| {
                let (k, d, left) = beside(track, p[0], p[1], hint);
                hint = Some(k);
                // Clear of the wider kerb strip of the two, from the edge
                // as the sim measures it (across, not along the bank).
                let s = st[k];
                let strip = track.kerb_strip(k);
                let to = s.half_width * (1.0 - s.bank.cos()) + strip[0].max(strip[1]) + CLEAR;
                if d < -PUSH_IN || d >= to {
                    return p;
                }
                moved = true;
                let o = (if left { 1.0 } else { -1.0 }) * (to - d);
                [p[0] + s.left.x * o, p[1] + s.left.y * o]
            })
            .collect();
        pushed += usize::from(moved);
    }
    report.push(format!("barriers on or by the edge of the asphalt: {pushed} moved to {CLEAR} m beyond the (wider) kerb strip"));
    // A debris fence on a ridge stands on a guard rail (or a wall, where
    // the ridge is as solid as one): the car hits that, the fence above is
    // drawn.
    for k in 0..barriers.len() {
        let c = &mut checks[barriers[k].check];
        if barriers[k].kind != BarrierKind::CatchFence || !matches!(c.status, Status::Present | Status::Moved) || c.prominence < RAIL_UNDER {
            continue;
        }
        let base = if c.prominence >= WALL_UNDER { BarrierKind::Wall } else { BarrierKind::GuardRail };
        c.kind = Some(base);
        c.on_fence = true;
        barriers[k].solid = false;
        let b = Barrier { kind: base, points: barriers[k].points.clone(), solid: true, check: barriers[k].check };
        barriers.push(b);
    }

    // Found: ridges walking out from the asphalt, chained along the lap.
    let mut lines: Vec<Line> = Vec::new();
    for left in [false, true].into_iter().filter(|_| find) {
        let sign = if left { 1.0 } else { -1.0 };
        let mut open: Vec<Line> = Vec::new();
        for (k, s) in st.iter().enumerate() {
            let edge = s.half_width * s.bank.cos();
            // On the inside of a bend, no further than most of its radius.
            let inside = (s.curvature > 0.0) == left && s.curvature.abs() > 1e-6;
            let to = if inside { (0.8 / s.curvature.abs() - edge).min(REACH) } else { REACH };
            let mut crossings = Vec::new();
            let mut run: Option<(f64, f64, f64)> = None;
            let mut t = 0.25;
            while t <= to + 0.25 {
                let o = sign * (edge + t);
                let (x, y) = (s.centre.x + s.left.x * o, s.centre.y + s.left.y * o);
                let r = t <= to && g.is_ridge(x, y);
                match (&mut run, r) {
                    (Some(rr), true) => {
                        rr.1 = t;
                        rr.2 = rr.2.max(g.height(x, y));
                    }
                    (None, true) => run = Some((t, t, g.height(x, y))),
                    (Some(rr), false) => {
                        crossings.push(Crossing { out: 0.5 * (rr.0 + rr.1), width: rr.1 - rr.0 + 0.25, top: rr.2 });
                        run = None;
                    }
                    (None, false) => {}
                }
                t += 0.25;
            }
            for c in crossings {
                fn last(l: &Line) -> (usize, Crossing) {
                    l.hits[l.hits.len() - 1]
                }
                let best = open
                    .iter_mut()
                    .filter(|l| last(l).0 != k && (k - last(l).0) as f64 * ds <= CHAIN_GAP && (last(l).1.out - c.out).abs() <= CHAIN_STEP * ((k - last(l).0) as f64).sqrt())
                    .min_by(|a, b| (last(a).1.out - c.out).abs().total_cmp(&(last(b).1.out - c.out).abs()));
                match best {
                    Some(l) => l.hits.push((k, c)),
                    None => open.push(Line { left, hits: vec![(k, c)] }),
                }
            }
            // Close the lines left behind.
            let (done, still): (Vec<Line>, Vec<Line>) = open.into_iter().partition(|l| (k - l.hits.last().expect("never empty").0) as f64 * ds > CHAIN_GAP);
            lines.extend(done);
            open = still;
        }
        lines.extend(open);
    }
    let span = |l: &Line| (l.hits[l.hits.len() - 1].0 - l.hits[0].0 + 1) as f64 * ds;
    lines.retain(|l| span(l) >= FOUND_MIN && l.hits.len() as f64 * ds >= FOUND_FILL * span(l));

    // Found lines away from every mapped barrier.
    let mapped_grid = SegGrid::new(&barriers.iter().map(|b| b.points.clone()).collect::<Vec<_>>(), 10.0);
    for l in &lines {
        let sign = if l.left { 1.0 } else { -1.0 };
        // Offsets smoothed: the median of five hits.
        let pts: Vec<(usize, [f64; 2], Crossing)> = (0..l.hits.len())
            .map(|j| {
                let (k, c) = l.hits[j];
                let near: Vec<f64> = l.hits[j.saturating_sub(2)..(j + 3).min(l.hits.len())].iter().map(|h| h.1.out).collect();
                let s = st[k];
                let o = sign * (s.half_width * s.bank.cos() + median(near));
                (k, [s.centre.x + s.left.x * o, s.centre.y + s.left.y * o], c)
            })
            .collect();
        let free: Vec<bool> = pts.iter().map(|(_, p, _)| mapped_grid.nearest(*p, MAPPED_NEAR).is_none()).collect();
        let mut j = 0;
        while j < pts.len() {
            if !free[j] {
                j += 1;
                continue;
            }
            let a = j;
            while j < pts.len() && free[j] {
                j += 1;
            }
            let run = &pts[a..j];
            if ((run[run.len() - 1].0 - run[0].0 + 1) as f64 * ds) < FOUND_MIN {
                continue;
            }
            let width = median(run.iter().map(|r| r.2.width).collect());
            let top = median(run.iter().map(|r| r.2.top).collect());
            let side = usize::from(l.left);
            let by_lane = run.iter().filter(|r| track.pit_wall_offset(r.0)[side].is_some()).count() * 2 >= run.len();
            let kind = if by_lane {
                BarrierKind::PitWall
            } else if width >= TYRES_WIDE {
                BarrierKind::TyreWall
            } else if top >= WALL_HIGH {
                BarrierKind::Wall
            } else {
                BarrierKind::GuardRail
            };
            let points: Vec<[f64; 2]> = run.iter().map(|r| r.1).collect();
            barriers.push(Barrier { kind, points: points.clone(), solid: true, check: checks.len() });
            checks.push(Check {
                way: None,
                tags: format!("DSM ridge {width:.1} m wide"),
                kind: Some(kind),
                length: length(&points),
                from_edge: median(run.iter().map(|r| r.2.out).collect()),
                s: st[run[0].0].s,
                left: l.left,
                status: Status::Found,
                shift: 0.0,
                prominence: f64::NAN,
                height: top,
                on_fence: false,
                solid: 0.0,
            });
        }
    }

    // Solid: within reach, nothing (but a plain fence) between it and the
    // track. Each barrier cut into runs of one or the other.
    let blockers: Vec<Vec<[f64; 2]>> = barriers.iter().map(|b| if b.kind == BarrierKind::Fence || !b.solid { Vec::new() } else { b.points.clone() }).collect();
    let grid = SegGrid::new(&blockers, 5.0);
    let mut out = Vec::new();
    for (bi, b) in barriers.iter().enumerate() {
        let samples = resample(&b.points, 1.0);
        let mut hint = None;
        let mut solid: Vec<bool> = samples
            .iter()
            .map(|&(p, _)| {
                let (k, d, left) = beside(track, p[0], p[1], hint);
                hint = Some(k);
                if d > REACH || !b.solid {
                    return false;
                }
                let s = st[k];
                let o = (if left { 1.0 } else { -1.0 }) * s.half_width * s.bank.cos();
                let e = [s.centre.x + s.left.x * o, s.centre.y + s.left.y * o];
                // Stop short of its own neighbourhood (a fence on a rail).
                let l = (p[0] - e[0]).hypot(p[1] - e[1]);
                let q = if l > 0.6 { [p[0] - (p[0] - e[0]) / l * 0.6, p[1] - (p[1] - e[1]) / l * 0.6] } else { e };
                !grid.crosses(e, q, bi)
            })
            .collect();
        // Short runs go with their neighbours.
        let min = MIN_RUN.ceil() as usize;
        let mut j = 0;
        while j < solid.len() {
            let a = j;
            while j < solid.len() && solid[j] == solid[a] {
                j += 1;
            }
            if j - a < min && (a > 0 || j < solid.len()) {
                let v = if a > 0 { solid[a - 1] } else { solid[j] };
                solid[a..j].iter_mut().for_each(|x| *x = v);
            }
        }
        let mut j = 0;
        while j < samples.len() {
            let a = j;
            while j < samples.len() && solid[j] == solid[a] {
                j += 1;
            }
            // Runs share their joint.
            let pts: Vec<[f64; 2]> = samples[a..(j + 1).min(samples.len())].iter().map(|s| s.0).collect();
            // Found lines only where a car can reach them: behind a mapped
            // barrier a ridge may be anything (a bank, a hedge's foot).
            let found = checks[b.check].status == Status::Found;
            if pts.len() >= 2 && (solid[a] || !found) {
                out.push(Barrier { kind: b.kind, points: simplify(&pts, 0.05), solid: solid[a], check: b.check });
            }
        }
    }
    for (ci, c) in checks.iter_mut().enumerate() {
        c.solid = out.iter().filter(|b| b.check == ci && b.solid).map(|b| length(&b.points)).sum();
    }

    let count = |s: Status| checks.iter().filter(|c| c.status == s).count();
    let unknown = checks.iter().filter(|c| c.kind.is_none()).count();
    report.push(format!(
        "barriers (OpenStreetMap, {} ways): within {REACH:.0} m of the asphalt {} present in the DSM, {} moved onto it, {} missing; {} further out; {unknown} of unknown kind and not in the DSM left out",
        checks.iter().filter(|c| c.way.is_some()).count(),
        count(Status::Present),
        count(Status::Moved),
        count(Status::Missing),
        count(Status::Far)
    ));
    let found: Vec<&Check> = checks.iter().filter(|c| c.status == Status::Found && c.solid > 0.0).collect();
    report.push(format!(
        "barriers found in the DSM, not mapped, where a car can reach them: {} ({:.0} m; {} more lines behind mapped barriers left out)",
        found.len(),
        found.iter().map(|c| c.solid).sum::<f64>(),
        checks.iter().filter(|c| c.status == Status::Found).count() - found.len()
    ));
    let on_fence: Vec<&Check> = checks.iter().filter(|c| c.on_fence).collect();
    report.push(format!(
        "debris fences on a ridge, so on a guard rail (or a wall): {} ({} on walls)",
        on_fence.len(),
        on_fence.iter().filter(|c| c.kind == Some(BarrierKind::Wall)).count()
    ));
    // How much of the lap has a solid barrier within reach, walking out
    // from each edge; the longest stretches without.
    let solid_grid = SegGrid::new(&out.iter().map(|b| if b.solid { b.points.clone() } else { Vec::new() }).collect::<Vec<_>>(), 5.0);
    let mut gaps: Vec<(f64, f64, bool)> = Vec::new();
    let mut covered = 0usize;
    for left in [false, true] {
        let sign = if left { 1.0 } else { -1.0 };
        let hit: Vec<bool> = st
            .iter()
            .map(|s| {
                let edge = s.half_width * s.bank.cos();
                let inside = (s.curvature > 0.0) == left && s.curvature.abs() > 1e-6;
                let to = if inside { (0.8 / s.curvature.abs()).min(edge + REACH) } else { edge + REACH };
                let p = |o: f64| [s.centre.x + s.left.x * sign * o, s.centre.y + s.left.y * sign * o];
                to <= edge || solid_grid.crosses(p(edge), p(to), usize::MAX)
            })
            .collect();
        covered += hit.iter().filter(|&&h| h).count();
        let mut k = 0;
        while k < n {
            if hit[k] {
                k += 1;
                continue;
            }
            let a = k;
            while k < n && !hit[k] {
                k += 1;
            }
            gaps.push((st[a].s, (k - a) as f64 * ds, left));
        }
    }
    gaps.sort_by(|a, b| b.1.total_cmp(&a.1));
    report.push(format!(
        "solid barriers within {REACH:.0} m of the asphalt along {:.0} % of the lap's sides; the longest stretches without: {}",
        100.0 * covered as f64 / (2 * n) as f64,
        gaps.iter().take(6).map(|g| format!("{:.0} m from {:.0} m {}", g.1, g.0, if g.2 { "left" } else { "right" })).collect::<Vec<_>>().join(", ")
    ));
    Measured { barriers: out, checks, report }
}

/// Drops points within `tol` of the line through their neighbours (and
/// keeps one at least every 20 m).
fn simplify(p: &[[f64; 2]], tol: f64) -> Vec<[f64; 2]> {
    if p.len() <= 2 {
        return p.to_vec();
    }
    let mut out = vec![p[0]];
    for k in 1..p.len() - 1 {
        let a = out[out.len() - 1];
        let (b, c) = (p[k], p[k + 1]);
        let (dx, dy) = (c[0] - a[0], c[1] - a[1]);
        let l = dx.hypot(dy);
        let d = if l < 1e-9 { 0.0 } else { ((b[0] - a[0]) * dy - (b[1] - a[1]) * dx).abs() / l };
        if d > tol || (c[0] - a[0]).hypot(c[1] - a[1]) > 20.0 {
            out.push(b);
        }
    }
    out.push(p[p.len() - 1]);
    out
}

/// Polyline segments bucketed on a grid.
struct SegGrid {
    cell: f64,
    segs: Vec<([f64; 2], [f64; 2], usize)>,
    buckets: HashMap<(i64, i64), Vec<usize>>,
}

impl SegGrid {
    fn new(lines: &[Vec<[f64; 2]>], cell: f64) -> Self {
        let mut segs = Vec::new();
        let mut buckets: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (li, l) in lines.iter().enumerate() {
            for w in l.windows(2) {
                let id = segs.len();
                segs.push((w[0], w[1], li));
                let (c0, c1) = ((w[0][0].min(w[1][0]) / cell).floor() as i64, (w[0][0].max(w[1][0]) / cell).floor() as i64);
                let (r0, r1) = ((w[0][1].min(w[1][1]) / cell).floor() as i64, (w[0][1].max(w[1][1]) / cell).floor() as i64);
                for c in c0..=c1 {
                    for r in r0..=r1 {
                        buckets.entry((c, r)).or_default().push(id);
                    }
                }
            }
        }
        Self { cell, segs, buckets }
    }

    fn near(&self, lo: [f64; 2], hi: [f64; 2]) -> Vec<usize> {
        let (c0, c1) = ((lo[0] / self.cell).floor() as i64, (hi[0] / self.cell).floor() as i64);
        let (r0, r1) = ((lo[1] / self.cell).floor() as i64, (hi[1] / self.cell).floor() as i64);
        let mut ids: Vec<usize> = (c0..=c1).flat_map(|c| (r0..=r1).map(move |r| (c, r))).filter_map(|k| self.buckets.get(&k)).flatten().copied().collect();
        ids.sort_unstable();
        ids.dedup();
        ids
    }

    /// The nearest line within `reach` of `p`.
    fn nearest(&self, p: [f64; 2], reach: f64) -> Option<usize> {
        self.nearest_but(p, reach, usize::MAX)
    }

    /// The nearest line but `skip` within `reach` of `p`.
    fn nearest_but(&self, p: [f64; 2], reach: f64, skip: usize) -> Option<usize> {
        self.near([p[0] - reach, p[1] - reach], [p[0] + reach, p[1] + reach])
            .into_iter()
            .filter(|&id| self.segs[id].2 != skip)
            .map(|id| {
                let (a, b, li) = self.segs[id];
                (seg_dist(p, a, b), li)
            })
            .filter(|(d, _)| *d <= reach)
            .min_by(|x, y| x.0.total_cmp(&y.0))
            .map(|(_, li)| li)
    }

    /// Whether the segment a-b crosses any line but `skip`.
    fn crosses(&self, a: [f64; 2], b: [f64; 2], skip: usize) -> bool {
        self.near([a[0].min(b[0]), a[1].min(b[1])], [a[0].max(b[0]), a[1].max(b[1])]).into_iter().any(|id| {
            let (p, q, li) = self.segs[id];
            li != skip && intersect(a, b, p, q)
        })
    }
}

fn seg_dist(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let l2 = dx * dx + dy * dy;
    let t = if l2 < 1e-12 { 0.0 } else { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0) };
    (p[0] - a[0] - t * dx).hypot(p[1] - a[1] - t * dy)
}

fn intersect(a: [f64; 2], b: [f64; 2], p: [f64; 2], q: [f64; 2]) -> bool {
    let cross = |o: [f64; 2], u: [f64; 2], v: [f64; 2]| (u[0] - o[0]) * (v[1] - o[1]) - (u[1] - o[1]) * (v[0] - o[0]);
    let (d1, d2) = (cross(p, q, a), cross(p, q, b));
    let (d3, d4) = (cross(a, b, p), cross(a, b, q));
    d1 * d2 < 0.0 && d3 * d4 < 0.0
}

/// Every kind, in the order the tables list them.
pub const KINDS: [BarrierKind; 6] = [BarrierKind::Wall, BarrierKind::PitWall, BarrierKind::GuardRail, BarrierKind::TyreWall, BarrierKind::CatchFence, BarrierKind::Fence];

/// Length per kind [m]: (kind, in all, solid).
pub fn length_by_kind<'a>(list: impl Iterator<Item = (BarrierKind, f64, bool)> + 'a) -> Vec<(BarrierKind, f64, f64)> {
    let mut v: Vec<(BarrierKind, f64, f64)> = KINDS.iter().map(|&k| (k, 0.0, 0.0)).collect();
    for (k, l, solid) in list {
        let e = v.iter_mut().find(|e| e.0 == k).expect("every kind");
        e.1 += l;
        if solid {
            e.2 += l;
        }
    }
    v
}

pub fn kind_name(k: BarrierKind) -> &'static str {
    match k {
        BarrierKind::GuardRail => "guard_rail",
        BarrierKind::TyreWall => "tyre_wall",
        BarrierKind::Wall => "wall",
        BarrierKind::PitWall => "pit_wall",
        BarrierKind::CatchFence => "catch_fence",
        BarrierKind::Fence => "fence",
    }
}

/// `barriers.txt`: every mapped way and found line.
pub fn text(m: &Measured, lengths: &str) -> String {
    let mut t = String::new();
    let _ = writeln!(t, "Barriers: OpenStreetMap's barrier ways checked against the AHN4 DSM, and the barriers it shows that are not mapped (APE-357).\n");
    for l in &m.report {
        let _ = writeln!(t, "{l}");
    }
    t.push_str(lengths);
    let _ = writeln!(
        t,
        "\nEach way and found line. s: where along the lap it comes nearest; edge: how far beyond the asphalt [m]; shift: where the DSM's profile across it (averaged along it, out to {SEARCH} m) peaks [m], + left of the way; prom: how far that peak stands over the profile's median [m] (seen from {PROMINENCE} m); h: the surface's top there above the ground, 90th percentile [m]; solid: metres a car can hit."
    );
    let _ = writeln!(t, "  {:>11} {:<36} {:<11} {:>6} {:>6} {:<5} {:>6} {:<8} {:>6} {:>5} {:>5} {:>6}", "way", "tags", "kind", "length", "s", "side", "edge", "status", "shift", "prom", "h", "solid");
    let mut checks: Vec<&Check> = m.checks.iter().collect();
    checks.sort_by_key(|c| (c.status, c.s as i64));
    for c in checks.into_iter().filter(|c| c.status != Status::Found || c.solid > 0.0) {
        let _ = writeln!(
            t,
            "  {:>11} {:<36} {:<11} {:>6.0} {:>6.0} {:<5} {:>6.1} {:<8} {:>+6.2} {:>5.2} {:>5.2} {:>6.0}",
            c.way.map_or_else(|| "-".into(), |w| w.to_string()),
            c.tags.chars().take(36).collect::<String>(),
            match (c.kind, c.on_fence) {
                (None, _) => "(left out)".to_string(),
                (Some(k), false) => kind_name(k).to_string(),
                (Some(k), true) => format!("{}+fence", kind_name(k)),
            },
            c.length,
            c.s,
            if c.left { "left" } else { "right" },
            c.from_edge,
            c.status.name(),
            c.shift,
            c.prominence,
            c.height,
            c.solid
        );
    }
    t
}

fn kind_rgb(k: BarrierKind) -> [u8; 3] {
    match k {
        BarrierKind::GuardRail => [255, 0, 255],
        BarrierKind::TyreWall => [255, 140, 0],
        BarrierKind::Wall => [255, 255, 255],
        BarrierKind::PitWall => [255, 255, 0],
        BarrierKind::CatchFence => [0, 255, 255],
        BarrierKind::Fence => [0, 110, 255],
    }
}

fn status_rgb(s: Status) -> [u8; 3] {
    match s {
        Status::Present => [0, 255, 0],
        Status::Moved => [255, 255, 0],
        Status::Missing => [255, 0, 0],
        Status::Found => [0, 255, 255],
        Status::Far => [140, 140, 140],
        Status::Hand => [255, 0, 255],
    }
}

/// Close-ups (`barriers.png`), one row per spot (name, station [m],
/// offset to the left of the centreline [m], size [m]), two panels at
/// 0.25 m per pixel: the DSM's height above ground (grey-blue to 3 m,
/// ridges orange) with the barriers coloured by their check (green
/// present, yellow moved, red missing, cyan found, grey far), and the
/// aerial photo with them by kind (white wall, yellow pit wall, magenta
/// guard rail, orange tyre wall, cyan debris fence, blue fence; dashed
/// where not solid). The asphalt's edges dark red.
pub fn closeups(i: &Inputs, photo: Option<&Photo>, m: &Measured, spots: &[(&str, f64, f64, f64)]) -> (usize, usize, Vec<u8>) {
    const PX: f64 = 0.25;
    const GAP: usize = 6;
    let w = (spots.iter().map(|s| s.3).fold(0.0, f64::max) / PX) as usize;
    let ww = 2 * w + GAP;
    let hh = spots.len() * (w + GAP);
    let mut img = vec![255u8; ww * hh * 3];
    let g = Ridges::new(i);
    for (si, &(_, s, off, size)) in spots.iter().enumerate() {
        let st = i.track.stations()[i.track.station_index(s)];
        let (cx, cy) = (st.centre.x + st.left.x * off, st.centre.y + st.left.y * off);
        let (x0, y1) = (cx - size / 2.0, cy + size / 2.0);
        let top = si * (w + GAP);
        let n = (size / PX) as usize;
        let mut put = |panel: usize, x: f64, y: f64, rgb: [u8; 3]| {
            let (c, r) = (((x - x0) / PX).floor(), ((y1 - y) / PX).floor());
            if c >= 0.0 && r >= 0.0 && (c as usize) < n && (r as usize) < n {
                let o = 3 * ((top + r as usize) * ww + panel * (w + GAP) + c as usize);
                img[o..o + 3].copy_from_slice(&rgb);
            }
        };
        for r in 0..n {
            for c in 0..n {
                let (x, y) = (x0 + (c as f64 + 0.5) * PX, y1 - (r as f64 + 0.5) * PX);
                let h = g.height(x, y);
                let v = if h.is_finite() { (h.clamp(0.0, 3.0) / 3.0 * 200.0) as u8 } else { 40 };
                let rgb = if g.is_ridge(x, y) { [v.saturating_add(55), v / 2 + 20, 0] } else { [v / 2, v / 2, v] };
                put(0, x, y, rgb);
                put(1, x, y, photo.and_then(|p| p.at(x + i.origin.0, y + i.origin.1)).unwrap_or([0, 0, 0]));
            }
        }
        for s in i.track.stations() {
            for side in [-1.0, 1.0] {
                let d = side * s.half_width * s.bank.cos();
                let (x, y) = (s.centre.x + s.left.x * d, s.centre.y + s.left.y * d);
                put(0, x, y, [170, 0, 0]);
                put(1, x, y, [170, 0, 0]);
            }
        }
        for b in &m.barriers {
            for (k, (p, _)) in resample(&b.points, 0.1).into_iter().enumerate() {
                put(0, p[0], p[1], status_rgb(m.checks[b.check].status));
                if b.solid || (k / 6) % 2 == 0 {
                    put(1, p[0], p[1], kind_rgb(b.kind));
                }
            }
        }
    }
    (ww, hh, img)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn way(tags: &[(&str, &str)]) -> Way {
        Way { id: 1, nodes: Vec::new(), points: Vec::new(), tags: tags.iter().map(|(k, v)| (k.to_string(), v.to_string())).collect() }
    }

    /// The tags as Zandvoort's mappers use them: tyre walls drawn as
    /// guard rails of tyres, guard rails as fences of that type, the pit
    /// wall named in its description; fences near the track debris fences.
    #[test]
    fn kinds_from_the_tags() {
        let k = |tags: &[(&str, &str)], near: bool| mapped_kind(&way(tags), near);
        assert_eq!(k(&[("barrier", "guard_rail"), ("material", "tyres")], true), Some(Some(BarrierKind::TyreWall)));
        assert_eq!(k(&[("barrier", "tyres")], true), Some(Some(BarrierKind::TyreWall)));
        assert_eq!(k(&[("barrier", "guard_rail")], true), Some(Some(BarrierKind::GuardRail)));
        assert_eq!(k(&[("barrier", "fence"), ("fence_type", "guard_rail")], true), Some(Some(BarrierKind::GuardRail)));
        assert_eq!(k(&[("barrier", "fence")], true), Some(Some(BarrierKind::CatchFence)));
        assert_eq!(k(&[("barrier", "fence")], false), Some(Some(BarrierKind::Fence)));
        assert_eq!(k(&[("barrier", "wall"), ("description", "Pitwall")], true), Some(Some(BarrierKind::PitWall)));
        assert_eq!(k(&[("barrier", "wall"), ("wall", "concrete")], true), Some(Some(BarrierKind::Wall)));
        assert_eq!(k(&[("barrier", "yes")], true), Some(None));
        assert_eq!(k(&[("barrier", "kerb")], true), None);
    }

    /// A synthetic surface: flat ground with a ridge `h` high, `w` wide,
    /// along y at x = `at`; flecks of grass every few cells.
    fn ridges(at: f64, w: f64, h: f32) -> Ridges {
        let (cols, rows, px) = (80, 80, 0.5);
        let mut hh = vec![0.0f32; cols * rows];
        let mut ridge = vec![false; cols * rows];
        for r in 0..rows {
            for c in 0..cols {
                let x = -20.0 + (c as f64 + 0.5) * px;
                if (x - at).abs() <= w / 2.0 {
                    hh[r * cols + c] = h;
                    ridge[r * cols + c] = true;
                } else if (r * 7 + c * 3) % 11 == 0 {
                    hh[r * cols + c] = 0.12;
                }
            }
        }
        Ridges { x0: -20.0, y1: 20.0, px, cols, rows, h: hh, ridge }
    }

    /// The profile across a way finds a rail beside it, how far and which
    /// side, and nothing where there is nothing.
    #[test]
    fn the_profile_finds_the_ridge_beside_a_way() {
        // A way along +y at x = 0: left of it is -x.
        let samples = resample(&[[0.0, -10.0], [0.0, 10.0]], 1.0);
        let (t, prominence, h) = profile(&ridges(-1.5, 0.5, 0.6), &samples);
        assert!((t - 1.5).abs() <= 0.25, "{t}");
        assert!(prominence > 0.4 && (h - 0.6).abs() < 1e-6, "{prominence} {h}");
        let (t, prominence, _) = profile(&ridges(0.0, 1.0, 0.9), &samples);
        assert!(t.abs() <= 0.5 && prominence > PROMINENCE, "on it: {t} {prominence}");
        let (_, prominence, _) = profile(&ridges(15.0, 0.5, 0.9), &samples);
        assert!(prominence < PROMINENCE, "nothing within reach: {prominence}");
    }

    /// Polyline helpers: resampling keeps the ends, segments cross.
    #[test]
    fn resample_and_cross() {
        let r = resample(&[[0.0, 0.0], [10.0, 0.0], [10.0, 5.5]], 1.0);
        assert_eq!(r.first().map(|p| p.0), Some([0.0, 0.0]));
        assert_eq!(r.last().map(|p| p.0), Some([10.0, 5.5]));
        assert_eq!(r.len(), 17);
        assert!(intersect([0.0, -1.0], [0.0, 1.0], [-1.0, 0.0], [1.0, 0.0]));
        assert!(!intersect([0.0, 0.5], [0.0, 1.0], [-1.0, 0.0], [1.0, 0.0]));
        let g = SegGrid::new(&[vec![[-1.0, 0.0], [1.0, 0.0]], vec![[-1.0, 3.0], [1.0, 3.0]]], 5.0);
        assert!(g.crosses([0.0, -1.0], [0.0, 1.0], usize::MAX) && !g.crosses([0.0, -1.0], [0.0, 1.0], 0));
        assert_eq!(g.nearest([0.2, 2.5], 1.0), Some(1));
    }
}
