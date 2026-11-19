//! Height and bank edits along the lap (APE-424): the edits file's
//! `[[elevation]]`, applied to the measured profile after it is smoothed
//! and before the knots are written (`build`, step 3), and the ground
//! beside the road made to follow (`Lift`).
//!
//! An edit is a few points along the lap, each a grid point (easting,
//! northing, taken to the nearest station of the built centreline) and a
//! value. `what` says which profile: `height` [m] or `bank` [deg, positive
//! when the left edge is higher]. `mode` says what the value is:
//!
//! - `set`: the profile's value there: a height in the terrain source's
//!   own vertical datum (the numbers its DTM holds, as `stations.csv`'s
//!   `z_measured`), so the edit does not move when the track frame's
//!   origin does, or a bank;
//! - `shift`: added to the measured value there [m or deg].
//!
//! Either way the edit is an offset from the measured profile: at each
//! point the value minus what was measured there (set) or the value
//! (shift), and between the points a monotone cubic through those offsets
//! (Fritsch and Carlson's slopes, flat at the first and last point: no
//! overshoot, no kink). So a set edit passes through its values and keeps
//! the measured crests and dips between its points, bent onto them.
//! Beyond the first and last point the offset fades out over `blend`
//! metres with a quintic smoothstep: value, slope and curvature continuous
//! at both ends of the fade. One point alone is a bump (or a dip) that
//! long either side. An edit may run across the start line.
//!
//! The ground beside the road follows ([`Lift`]): at a ground point the
//! nearest station's change (its height change, plus the bank change's
//! tilt out to the asphalt's edge and the banked verge, [`FULL_BEYOND`])
//! in full, fading out over the edit's `verge` metres beyond (quintic
//! smoothstep), and over less where another leg of the lap passes closer
//! (to half the gap), so the ground meets the other leg unchanged. The
//! heightmap, the pit lane and so whatever the sim places on the ground
//! (barriers, stands, trees, the verge's outer edge) follow.

use std::collections::HashMap;

type P = (f64, f64);

/// Height or bank.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum What {
    Height,
    Bank,
}

impl What {
    pub fn name(self) -> &'static str {
        match self {
            Self::Height => "height",
            Self::Bank => "bank",
        }
    }

    /// The value's unit.
    pub fn unit(self) -> &'static str {
        match self {
            Self::Height => "m",
            Self::Bank => "deg",
        }
    }
}

/// The value is the profile's (set) or added to it (shift).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    Set,
    Shift,
}

impl Mode {
    pub fn name(self) -> &'static str {
        match self {
            Self::Set => "set",
            Self::Shift => "shift",
        }
    }
}

/// The fade beyond the end points by default [m].
pub const DEFAULT_BLEND: f64 = 30.0;
/// The fade's range [m].
pub const BLEND_RANGE: [f64; 2] = [5.0, 1000.0];
/// How far beyond the banked verge the ground follows by default [m].
pub const DEFAULT_VERGE: f64 = 25.0;
/// The verge's range [m].
pub const VERGE_RANGE: [f64; 2] = [0.0, 200.0];
/// A bank (set) or a bank shift within this [deg].
pub const BANK_LIMIT: f64 = 35.0;
/// A height shift within this [m].
pub const SHIFT_LIMIT: f64 = 30.0;
/// A height (set) within this [m]: the Dead Sea's shore to the highest roads.
pub const HEIGHT_RANGE: [f64; 2] = [-500.0, 6000.0];
/// An edit's points at least this far apart along the lap [m].
pub const MIN_SPACING: f64 = 2.0;
/// From an edit's first point to its last at most this share of the lap
/// (longer reads as points out of driving order).
pub const MAX_SPAN: f64 = 0.5;
/// The ground follows the road's change in full out to this beyond the
/// asphalt's edge (the banked verge the track lays), then fades [m].
pub const FULL_BEYOND: f64 = 2.0;

/// One edit as the build applies it.
#[derive(Debug, Clone, PartialEq)]
pub struct Edit {
    pub id: String,
    pub what: What,
    pub mode: Mode,
    /// Grid easting, northing [m] and the value (m or deg).
    pub points: Vec<[f64; 3]>,
    pub blend: f64,
    pub verge: f64,
}

/// What one edit did to the profile.
#[derive(Debug, Clone, PartialEq)]
pub struct Done {
    /// Its first and last point along the lap [m] (`to` below `from` runs
    /// across the start line).
    pub from: f64,
    pub to: f64,
    /// Per point: s [m], the value before and after (absolute height in
    /// the terrain's datum [m], or bank [deg]).
    pub points: Vec<[f64; 3]>,
    /// The largest change [m or deg] and its s [m].
    pub max_change: f64,
    pub max_at: f64,
    /// Stations it changed.
    pub stations: usize,
}

/// An edit's outcome: done, or why not.
#[derive(Debug, Clone, PartialEq)]
pub struct Applied {
    pub id: String,
    pub what: What,
    pub mode: Mode,
    pub result: Result<Done, String>,
}

impl Applied {
    /// The outcome's message for the report.
    pub fn message(&self) -> String {
        match &self.result {
            Err(e) => e.clone(),
            Ok(d) => {
                let u = self.what.unit();
                let pts: Vec<String> = d.points.iter().map(|p| format!("s {:.0}: {:.2} -> {:.2}", p[0], p[1], p[2])).collect();
                format!(
                    "{} {} at {} point(s), s {:.1} .. {:.1} m; {} stations changed, at most {:+.2} {u} (s {:.0}); {u}: {}",
                    self.what.name(),
                    self.mode.name(),
                    d.points.len(),
                    d.from,
                    d.to,
                    d.stations,
                    d.max_change,
                    d.max_at,
                    pts.join(", ")
                )
            }
        }
    }
}

// ---- the offset along the lap ----

/// Slopes for a monotone cubic through (u, d) (u increasing): Fritsch and
/// Carlson's harmonic mean of the neighbouring secants where they agree in
/// sign, else flat; flat at the ends.
pub fn slopes(u: &[f64], d: &[f64]) -> Vec<f64> {
    let n = u.len();
    let mut m = vec![0.0; n];
    for k in 1..n.saturating_sub(1) {
        let (h0, h1) = (u[k] - u[k - 1], u[k + 1] - u[k]);
        let (s0, s1) = ((d[k] - d[k - 1]) / h0, (d[k + 1] - d[k]) / h1);
        if s0 * s1 > 0.0 {
            // Weighted harmonic mean (Fritsch and Butland), which keeps
            // the curve monotone between the points.
            let (w0, w1) = (2.0 * h1 + h0, h1 + 2.0 * h0);
            m[k] = (w0 + w1) / (w0 / s0 + w1 / s1);
        }
    }
    m
}

/// 1 at 0, 0 at 1 and beyond, with zero slope and curvature at both (one
/// minus the quintic smoothstep).
pub fn fade(t: f64) -> f64 {
    if t <= 0.0 {
        return 1.0;
    }
    if t >= 1.0 {
        return 0.0;
    }
    1.0 - t * t * t * (t * (6.0 * t - 15.0) + 10.0)
}

/// The offset at `x` [m from the first point, along the lap] of the curve
/// through (u, d) with slopes `m`, faded out over `blend` beyond the ends.
pub fn offset_at(u: &[f64], d: &[f64], m: &[f64], blend: f64, x: f64) -> f64 {
    let n = u.len();
    let last = u[n - 1];
    if x <= 0.0 {
        return d[0] * fade(-x / blend);
    }
    if x >= last {
        return d[n - 1] * fade((x - last) / blend);
    }
    let k = u.partition_point(|&v| v <= x).clamp(1, n - 1) - 1;
    let h = u[k + 1] - u[k];
    let t = (x - u[k]) / h;
    let (t2, t3) = (t * t, t * t * t);
    (2.0 * t3 - 3.0 * t2 + 1.0) * d[k] + (t3 - 2.0 * t2 + t) * h * m[k] + (-2.0 * t3 + 3.0 * t2) * d[k + 1] + (t3 - t2) * h * m[k + 1]
}

/// A value of a closed profile at `x` along the lap (stations at `s`,
/// increasing from 0, the lap `length`): straight between stations.
fn value_at(v: &[f64], s: &[f64], length: f64, x: f64) -> f64 {
    let n = s.len();
    let x = x.rem_euclid(length);
    let k = s.partition_point(|&a| a <= x).max(1) - 1;
    let (s1, v1) = if k + 1 < n { (s[k + 1], v[k + 1]) } else { (length, v[0]) };
    let h = (s1 - s[k]).max(1e-9);
    v[k] + (v1 - v[k]) * (x - s[k]) / h
}

/// Where along the lap the grid point `p` is: the nearest station, plus
/// its distance along that station's tangent [m].
pub fn s_of(centre: &[P], lefts: &[P], s: &[f64], length: f64, p: P) -> f64 {
    let j = (0..centre.len()).min_by(|&a, &b| dist(centre[a], p).total_cmp(&dist(centre[b], p))).unwrap_or(0);
    let t = (lefts[j].1, -lefts[j].0);
    (s[j] + (p.0 - centre[j].0) * t.0 + (p.1 - centre[j].1) * t.1).rem_euclid(length)
}

fn dist(a: P, b: P) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

/// The stations of the lap the build applies the edits to: from the start
/// line, 1 m apart.
#[derive(Debug, Clone, Copy)]
pub struct Lap<'a> {
    pub centre: &'a [P],
    pub lefts: &'a [P],
    /// Distance from the start line [m].
    pub s: &'a [f64],
    pub length: f64,
}

/// The edits applied in order to `height` (in the terrain's datum [m]) and
/// `bank` [deg], per station; each edit's outcome, and per station the
/// ids of the edits that changed it and the widest verge among them [m].
pub fn apply(edits: &[Edit], lap: &Lap, height: &mut [f64], bank: &mut [f64]) -> (Vec<Applied>, Vec<Vec<String>>, Vec<f64>) {
    let m = lap.s.len();
    let mut by = vec![Vec::new(); m];
    let mut verge = vec![0.0f64; m];
    let mut out = Vec::new();
    for e in edits {
        let values = if e.what == What::Height { &mut *height } else { &mut *bank };
        let result = apply_one(e, lap, values).map(|(done, changed)| {
            for j in changed {
                by[j].push(e.id.clone());
                verge[j] = verge[j].max(e.verge);
            }
            done
        });
        out.push(Applied { id: e.id.clone(), what: e.what, mode: e.mode, result });
    }
    (out, by, verge)
}

/// One edit on `v`: what it did and the stations it changed.
fn apply_one(e: &Edit, lap: &Lap, v: &mut [f64]) -> Result<(Done, Vec<usize>), String> {
    let (s, length) = (lap.s, lap.length);
    if e.points.is_empty() {
        return Err("no points".into());
    }
    let at: Vec<f64> = e.points.iter().map(|p| s_of(lap.centre, lap.lefts, s, length, (p[0], p[1]))).collect();
    let u: Vec<f64> = at.iter().map(|&a| (a - at[0]).rem_euclid(length)).collect();
    for k in 1..u.len() {
        if u[k] - u[k - 1] < MIN_SPACING {
            return Err(format!(
                "its points are not in driving order {MIN_SPACING} m apart or more: point {} (s {:.1}) is {:.1} m on from point {} (s {:.1})",
                k + 1,
                at[k],
                u[k] - u[k - 1],
                k,
                at[k - 1]
            ));
        }
    }
    // Two points the wrong way round read as an edit round nearly the
    // whole lap: one longer than half the lap is refused (make two).
    let span = u[u.len() - 1];
    if span > MAX_SPAN * length || span + 2.0 * e.blend > length - 1.0 {
        return Err(format!(
            "from its first point to its last is {span:.0} m in driving order (with 2 x {:.0} m of blend), over half the {length:.0} m lap: are its points in driving order? (a longer edit: make it two)",
            e.blend
        ));
    }
    let before: Vec<f64> = at.iter().map(|&x| value_at(v, s, length, x)).collect();
    let d: Vec<f64> = e.points.iter().zip(&before).map(|(p, b)| if e.mode == Mode::Set { p[2] - b } else { p[2] }).collect();
    let slope = slopes(&u, &d);
    let mut changed = Vec::new();
    let (mut max_change, mut max_at) = (0.0f64, at[0]);
    for (j, value) in v.iter_mut().enumerate() {
        let mut x = (s[j] - at[0]).rem_euclid(length);
        if x > span + e.blend {
            x -= length;
            if x < -e.blend {
                continue;
            }
        }
        let off = offset_at(&u, &d, &slope, e.blend, x);
        if off != 0.0 {
            *value += off;
            changed.push(j);
            if off.abs() > max_change.abs() {
                (max_change, max_at) = (off, s[j]);
            }
        }
    }
    let points = at.iter().zip(&before).map(|(&x, &b)| [x, b, value_at(v, s, length, x)]).collect();
    Ok((Done { from: at[0], to: at[at.len() - 1], points, max_change, max_at, stations: changed.len() }, changed))
}

// ---- the ground beside the road ----

/// The ground's change beside the edited road (see the module doc): empty
/// without edits, when every query is `None` and the ground as measured.
#[derive(Debug, Clone, Default)]
pub struct Lift {
    /// Per station (1 m apart from the start line): grid position, left
    /// normal, how far out the road's change holds in full (half the
    /// asphalt's level width and [`FULL_BEYOND`]), its height change [m],
    /// its bank's change in tangent, and over how far beyond it fades [m]
    /// (0: not edited).
    pos: Vec<P>,
    left: Vec<P>,
    full: Vec<f64>,
    dz: Vec<f64>,
    dt: Vec<f64>,
    reach: Vec<f64>,
    /// [west, south, east, north] where any change lies.
    bbox: [f64; 4],
    cell: f64,
    /// The stations near the change, by cell.
    buckets: HashMap<(i64, i64), Vec<usize>>,
    /// Farthest a change reaches from its station [m].
    radius: f64,
}

/// Bucket size for the stations [m].
const LIFT_CELL: f64 = 10.0;

impl Lift {
    /// No change.
    pub fn none() -> Self {
        Self::default()
    }

    pub fn is_empty(&self) -> bool {
        self.buckets.is_empty()
    }

    /// From the stations (grid positions `centre`, left normals, level
    /// widths [m]), their height changes [m], bank changes (in tangent) and
    /// verges [m] (0 where not edited).
    pub fn new(centre: &[P], lefts: &[P], width: &[f64], dz: &[f64], dt: &[f64], verge: &[f64]) -> Self {
        let m = centre.len();
        let edited: Vec<usize> = (0..m).filter(|&j| dz[j] != 0.0 || dt[j] != 0.0).collect();
        if edited.is_empty() {
            return Self::none();
        }
        let full: Vec<f64> = width.iter().map(|w| 0.5 * w + FULL_BEYOND).collect();
        // Along-lap distance between stations (1 m apart).
        let along = |a: usize, b: usize| {
            let k = a.abs_diff(b);
            k.min(m - k) as f64
        };
        let mut reach = vec![0.0; m];
        for &j in &edited {
            // Another leg of the lap: a station much nearer in space than
            // along the lap (a hairpin's other side, a parallel straight).
            let gap = (0..m).filter(|&i| along(i, j) > 20.0 && along(i, j) > 3.0 * dist(centre[i], centre[j])).map(|i| dist(centre[i], centre[j])).fold(f64::INFINITY, f64::min);
            reach[j] = verge[j].min((0.5 * gap - full[j]).max(0.5));
        }
        let radius = edited.iter().map(|&j| full[j] + reach[j]).fold(0.0, f64::max);
        let (mut w, mut s, mut e, mut n) = (f64::MAX, f64::MAX, f64::MIN, f64::MIN);
        for &j in &edited {
            let r = full[j] + reach[j];
            (w, s, e, n) = (w.min(centre[j].0 - r), s.min(centre[j].1 - r), e.max(centre[j].0 + r), n.max(centre[j].1 + r));
        }
        // Every station that can be the nearest to a point in the box.
        let mut buckets: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (j, p) in centre.iter().enumerate() {
            if p.0 >= w - radius && p.0 <= e + radius && p.1 >= s - radius && p.1 <= n + radius {
                buckets.entry(((p.0 / LIFT_CELL).floor() as i64, (p.1 / LIFT_CELL).floor() as i64)).or_default().push(j);
            }
        }
        Self { pos: centre.to_vec(), left: lefts.to_vec(), full, dz: dz.to_vec(), dt: dt.to_vec(), reach, bbox: [w, s, e, n], cell: LIFT_CELL, buckets, radius }
    }

    /// The ground's change at a grid point [m], or None where there is none.
    pub fn at(&self, e: f64, n: f64) -> Option<f64> {
        let b = self.bbox;
        if self.buckets.is_empty() || e < b[0] || e > b[2] || n < b[1] || n > b[3] {
            return None;
        }
        let r = (self.radius / self.cell).ceil() as i64;
        let (kx, ky) = ((e / self.cell).floor() as i64, (n / self.cell).floor() as i64);
        let mut best: Option<(usize, f64)> = None;
        for bx in kx - r..=kx + r {
            for by in ky - r..=ky + r {
                for &j in self.buckets.get(&(bx, by)).into_iter().flatten() {
                    let d = dist(self.pos[j], (e, n));
                    if best.is_none_or(|(_, bd)| d < bd) {
                        best = Some((j, d));
                    }
                }
            }
        }
        let (j, d) = best?;
        if d > self.radius || (self.dz[j] == 0.0 && self.dt[j] == 0.0) {
            return None;
        }
        let off = (e - self.pos[j].0) * self.left[j].0 + (n - self.pos[j].1) * self.left[j].1;
        let full = self.full[j];
        let w = if off.abs() <= full { 1.0 } else { fade((off.abs() - full) / self.reach[j].max(1e-9)) };
        let change = w * (self.dz[j] + self.dt[j] * off.clamp(-full, full));
        (change != 0.0).then_some(change)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A circle of radius r round (0, 0), anticlockwise from (r, 0), a
    /// station a metre: centres, left normals (inwards), s and the length.
    fn circle(r: f64) -> (Vec<P>, Vec<P>, Vec<f64>, f64) {
        let length = std::f64::consts::TAU * r;
        let m = length.round() as usize;
        let ds = length / m as f64;
        let a = |j: usize| j as f64 * ds / r;
        let centre = (0..m).map(|j| (r * a(j).cos(), r * a(j).sin())).collect();
        let lefts = (0..m).map(|j| (-a(j).cos(), -a(j).sin())).collect();
        let s = (0..m).map(|j| j as f64 * ds).collect();
        (centre, lefts, s, length)
    }

    fn at_s(r: f64, x: f64) -> [f64; 2] {
        let a = x / r;
        [r * a.cos(), r * a.sin()]
    }

    fn edit(what: What, mode: Mode, pts: &[(f64, f64)], r: f64, blend: f64) -> Edit {
        Edit { id: "z1".into(), what, mode, points: pts.iter().map(|&(x, v)| { let g = at_s(r, x); [g[0], g[1], v] }).collect(), blend, verge: 20.0 }
    }

    /// Set heights are hit at their points, the measured shape is kept
    /// between them (bent onto them), and beyond the blend nothing moves.
    #[test]
    fn set_hits_its_values_and_fades_out() {
        let r = 400.0;
        let (centre, lefts, s, length) = circle(r);
        let lap = Lap { centre: &centre, lefts: &lefts, s: &s, length };
        let measured: Vec<f64> = s.iter().map(|x| 100.0 + 2.0 * (x / 50.0).sin()).collect();
        let mut h = measured.clone();
        let mut b = vec![0.0; s.len()];
        let e = edit(What::Height, Mode::Set, &[(500.0, 110.0), (800.0, 104.0), (1100.0, 107.5)], r, 40.0);
        let (out, by, verge) = apply(&[e], &lap, &mut h, &mut b);
        let done = out[0].result.as_ref().unwrap();
        for (p, want) in done.points.iter().zip([110.0, 104.0, 107.5]) {
            assert!((p[2] - want).abs() < 1e-3, "{p:?}");
        }
        for (j, x) in s.iter().enumerate() {
            if *x < 460.0 - 0.5 || *x > 1140.0 + 0.5 {
                assert_eq!(h[j], measured[j], "s {x}");
                assert!(by[j].is_empty() && verge[j] == 0.0);
            }
        }
        // The bank is untouched.
        assert!(b.iter().all(|&v| v == 0.0));
    }

    /// The fade is C1 (and C2) at both of its ends: no step and no slope
    /// jump in the edited profile, on a straight measured slope.
    #[test]
    fn the_blend_is_smooth_at_both_ends() {
        let (u, d) = ([0.0, 100.0, 250.0], [3.0, -1.0, 2.0]);
        let m = slopes(&u, &d);
        let blend = 30.0;
        let f = |x: f64| offset_at(&u, &d, &m, blend, x);
        let h = 1e-4;
        for x in [-blend, 0.0, 100.0, 250.0, 250.0 + blend] {
            let (a, b) = (f(x - h), f(x + h));
            assert!((a - b).abs() < 1e-6, "step at {x}: {a} {b}");
            let (sa, sb) = ((f(x) - f(x - h)) / h, (f(x + h) - f(x)) / h);
            assert!((sa - sb).abs() < 1e-3, "slope jump at {x}: {sa} {sb}");
        }
        // Values at the points, nothing beyond the blend, flat at the ends.
        assert!((f(0.0) - 3.0).abs() < 1e-12 && (f(100.0) + 1.0).abs() < 1e-12 && (f(250.0) - 2.0).abs() < 1e-12);
        assert_eq!(f(-blend - 0.1), 0.0);
        assert_eq!(f(250.0 + blend + 0.1), 0.0);
        // Monotone between points: no overshoot past the values.
        for k in 0..=250 {
            let v = f(f64::from(k));
            assert!((-1.0 - 1e-9..=3.0 + 1e-9).contains(&v), "{k}: {v}");
        }
    }

    /// An edit across the start line: its points either side of s = 0.
    #[test]
    fn an_edit_runs_across_the_start_line() {
        let r = 300.0;
        let (centre, lefts, s, length) = circle(r);
        let lap = Lap { centre: &centre, lefts: &lefts, s: &s, length };
        let mut h = vec![50.0; s.len()];
        let mut b = vec![2.0; s.len()];
        let e = edit(What::Bank, Mode::Set, &[(length - 60.0, 8.0), (40.0, 8.0)], r, 20.0);
        let (out, _, _) = apply(&[e], &lap, &mut h, &mut b);
        let done = out[0].result.as_ref().unwrap();
        assert!((done.from - (length - 60.0)).abs() < 0.01 && (done.to - 40.0).abs() < 0.01, "{done:?}");
        let at = |x: f64| b[s.partition_point(|&v| v < x.rem_euclid(length)) % s.len()];
        for x in [-59.0, -30.0, 0.0, 20.0, 39.0] {
            assert!((at(x) - 8.0).abs() < 1e-6, "s {x}: {}", at(x));
        }
        assert!((at(-90.0) - 2.0).abs() < 1e-9 && (at(70.0) - 2.0).abs() < 1e-9);
        assert!(h.iter().all(|&v| v == 50.0));
    }

    /// A shift with one point is a smooth bump; points out of driving
    /// order, too close or covering the lap are refused.
    #[test]
    fn one_point_shifts_and_bad_orders() {
        let r = 200.0;
        let (centre, lefts, s, length) = circle(r);
        let lap = Lap { centre: &centre, lefts: &lefts, s: &s, length };
        let mut h = vec![10.0; s.len()];
        let mut b = vec![0.0; s.len()];
        let bump = edit(What::Height, Mode::Shift, &[(300.0, 1.5)], r, 30.0);
        let (out, by, _) = apply(&[bump], &lap, &mut h, &mut b);
        let d = out[0].result.as_ref().unwrap();
        assert!((d.max_change - 1.5).abs() < 1e-3 && d.stations >= 58 && d.stations <= 61, "{d:?}");
        assert!(by.iter().filter(|v| !v.is_empty()).count() == d.stations);
        for (bad, says) in [
            (edit(What::Height, Mode::Shift, &[(300.0, 1.0), (250.0, 1.0)], r, 30.0), "driving order"),
            (edit(What::Height, Mode::Shift, &[(300.0, 1.0), (301.0, 1.0)], r, 30.0), "driving order"),
            (edit(What::Height, Mode::Shift, &[(0.0, 1.0), (700.0, 1.0)], r, 30.0), "over half"),
        ] {
            let (out, _, _) = apply(&[bad], &lap, &mut h, &mut b);
            assert!(out[0].result.as_ref().unwrap_err().contains(says), "{:?}", out[0]);
        }
    }

    /// The ground follows the road in full out to the banked verge, fades
    /// out over the verge, follows the bank's tilt, and stops short of
    /// another leg of the lap passing near.
    #[test]
    fn the_ground_follows_the_road() {
        // A straight along x, y = 0, left normal +y; 10 m of asphalt.
        let m = 400;
        let centre: Vec<P> = (0..m).map(|j| (j as f64, 0.0)).collect();
        let lefts = vec![(0.0, 1.0); m];
        let width = vec![10.0; m];
        let dz: Vec<f64> = (0..m).map(|j| if (100..200).contains(&j) { 2.0 } else { 0.0 }).collect();
        let dt: Vec<f64> = (0..m).map(|j| if (100..200).contains(&j) { 0.1 } else { 0.0 }).collect();
        let verge: Vec<f64> = (0..m).map(|j| if (100..200).contains(&j) { 20.0 } else { 0.0 }).collect();
        let lift = Lift::new(&centre, &lefts, &width, &dz, &dt, &verge);
        assert!(!lift.is_empty());
        // On the centreline, at the left edge (+0.5 m tilt), at the end of
        // the banked verge (7 m out: +0.7 m), halfway through the fade.
        assert!((lift.at(150.0, 0.0).unwrap() - 2.0).abs() < 1e-9);
        assert!((lift.at(150.0, 5.0).unwrap() - 2.5).abs() < 1e-9);
        assert!((lift.at(150.0, -7.0).unwrap() - 1.3).abs() < 1e-9);
        assert!((lift.at(150.0, 17.0).unwrap() - 0.5 * 2.7).abs() < 1e-9);
        assert_eq!(lift.at(150.0, 27.5), None);
        // Continuous across the fade's end and across the edit's end.
        let (a, b) = (lift.at(150.0, 26.999).unwrap_or(0.0), lift.at(150.0, 27.001).unwrap_or(0.0));
        assert!((a - b).abs() < 1e-6);
        assert_eq!(lift.at(250.0, 0.0), None);
        assert_eq!(Lift::new(&centre, &lefts, &width, &vec![0.0; m], &vec![0.0; m], &vec![0.0; m]).at(150.0, 0.0), None);

        // A hairpin: the leg back 30 m away (y = 30, driving -x), not
        // edited; the fade stops at the middle between the legs.
        let mut c2 = centre.clone();
        let mut l2 = lefts.clone();
        c2.extend((0..m).map(|j| ((m - 1 - j) as f64, 30.0)));
        l2.extend(vec![(0.0, -1.0); m]);
        let pad = |v: &[f64]| v.iter().copied().chain(std::iter::repeat_n(0.0, m)).collect::<Vec<f64>>();
        let lift = Lift::new(&c2, &l2, &[width.clone(), width].concat(), &pad(&dz), &pad(&dt), &pad(&verge));
        assert!(lift.at(150.0, 14.9).unwrap_or(0.0).abs() < 1e-3, "{:?}", lift.at(150.0, 14.9));
        assert_eq!(lift.at(150.0, 15.1), None);
        assert!(lift.at(150.0, 9.0).unwrap() > 0.5);
    }
}
