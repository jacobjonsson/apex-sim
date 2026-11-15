//! Racing line and speed profile for a robot driver.
//!
//! **Line.** A minimum-curvature line: one lateral offset per centreline
//! station, chosen to minimise the sum of squared second differences of the
//! horizontal line points (the discrete integral of curvature squared)
//! with every offset inside the band `[-w, w]` (`w`: the station's half
//! width less an inset, see [`RacingLine::minimum_curvature`]). That is a convex
//! quadratic programme with box constraints; it is solved by projected
//! successive over-relaxation, coarse to fine (32 m, 16, 8, 4, 2 m grids,
//! then the stations themselves), so the long wavelengths that Gauss-Seidel
//! is slow on are settled on the coarse grids. Minimum curvature is not
//! minimum time (it ignores where the car is power-limited), but it is the
//! usual first approximation and it is robust.
//!
//! **Speed.** [`RacingLine::speed_profile`]: the highest speed each point
//! allows on a friction ellipse (lateral grip against the line's curvature),
//! then a forward pass (traction and engine power, less drag) and a
//! backward pass (braking plus drag), each limited by the lateral grip the
//! curvature is already using. Twice round the lap so the passes wrap.
//!
//! **Hills and banking.** Grade takes `g sin(grade)` off the forward pass
//! (uphill) and adds it to braking. Vertical curvature changes the load:
//! the tires are pressed down by `g cos(grade) + v^2 k_v` (k_v > 0 in a
//! dip, < 0 over a crest), so every grip limit scales with that load over
//! `g` (a crest at speed leaves less grip to turn and brake with; the load
//! never drops below 5 % here). Banking into the corner adds `g sin(bank)`
//! of lateral grip, banking away takes it off.
//!
//! **Downforce** ([`GripLimits::downforce`]) presses the tires down by
//! `downforce v^2` on top of that, exactly as a dip's vertical curvature
//! does, so it enters every limit the same way: more grip with speed.

use crate::Track;
use apex_core::math::Vec3;

/// Standard gravity [m/s^2].
const GRAVITY: f64 = 9.81;
/// The speed profile never counts on less normal load than this share of
/// the car's weight (over a sharp crest at speed).
const MIN_LOAD: f64 = 0.05;

/// A line round the track, sampled at the centreline stations.
#[derive(Debug, Clone)]
pub struct RacingLine {
    /// Lateral offset from the centreline at each station [m], positive left.
    pub offsets: Vec<f64>,
    /// Line points (centreline point moved `offset` along `left`).
    pub points: Vec<Vec3>,
    /// Unit horizontal direction of travel along the line.
    pub tangents: Vec<Vec3>,
    /// Horizontal curvature of the line [1/m], positive = bending left.
    pub curvature: Vec<f64>,
    /// Distance along the line from station 0 to each station [m].
    pub distance: Vec<f64>,
    /// Grade along the line (rise over horizontal run) [-].
    pub grade: Vec<f64>,
    /// Vertical curvature of the line's profile [1/m]: positive in a dip
    /// (compression), negative over a crest.
    pub vertical_curvature: Vec<f64>,
    /// Bank angle at each station [rad], positive raises the left edge.
    pub bank: Vec<f64>,
    /// Lap length along the line [m].
    pub length: f64,
}

/// What the car can do, for [`RacingLine::speed_profile`].
#[derive(Debug, Clone, Copy)]
pub struct GripLimits {
    /// Lateral acceleration with no longitudinal demand [m/s^2].
    pub lateral: f64,
    /// Braking deceleration with no lateral demand [m/s^2].
    pub braking: f64,
    /// Driving acceleration the tires allow with no lateral demand [m/s^2].
    pub traction: f64,
    /// Speed cap [m/s].
    pub top_speed: f64,
    /// Aerodynamic downforce per unit mass over speed squared [1/m]: at
    /// speed v the tires are pressed down by an extra `downforce v^2`
    /// [m/s^2] (0 for a car without wings).
    pub downforce: f64,
}

/// Target speed [m/s] at each station of a line.
#[derive(Debug, Clone)]
pub struct SpeedProfile {
    pub speed: Vec<f64>,
    /// Longitudinal acceleration the profile asks for at each station
    /// [m/s^2] (from the speed change to the next station).
    pub accel: Vec<f64>,
}

impl SpeedProfile {
    /// Lap time [s] the profile predicts for `line` (flying lap).
    pub fn lap_time(&self, line: &RacingLine) -> f64 {
        let n = self.speed.len();
        (0..n).map(|i| line.segment(i) / (0.5 * (self.speed[i] + self.speed[(i + 1) % n])).max(0.1)).sum()
    }
}

impl RacingLine {
    /// The centreline itself as a line (all offsets zero).
    pub fn centreline(track: &Track) -> Self {
        Self::from_offsets(track, vec![0.0; track.stations().len()])
    }

    /// Minimum-curvature line with the line point kept `inset` [m] inside
    /// the track edge (half the car's track and a margin), wherever the
    /// track is wider than that; on the centreline where it is not.
    pub fn minimum_curvature(track: &Track, inset: f64) -> Self {
        let st = track.stations();
        let n = st.len();
        let length = track.length();
        let band = |half_width: f64| (half_width - inset).max(0.0);
        // Coarse to fine; each level starts from the previous one's offsets.
        let mut coarse: Option<(Vec<f64>, f64)> = None; // offsets, spacing
        let fine_ds = length / n as f64;
        for h in [32.0, 16.0, 8.0, 4.0, 2.0, fine_ds] {
            let m = if h == fine_ds { n } else { (length / h).round().max(8.0) as usize };
            let ds = length / m as f64;
            let (centre, left, w): (Vec<Vec3>, Vec<Vec3>, Vec<f64>) = if m == n {
                (st.iter().map(|s| s.centre).collect(), st.iter().map(|s| s.left).collect(), st.iter().map(|s| band(s.half_width)).collect())
            } else {
                let samples: Vec<(Vec3, Vec3, f64)> = (0..m).map(|j| sample_station(track, j as f64 * ds)).collect();
                (samples.iter().map(|q| q.0).collect(), samples.iter().map(|q| q.1).collect(), samples.iter().map(|q| band(q.2)).collect())
            };
            let mut off: Vec<f64> = match &coarse {
                None => vec![0.0; m],
                Some((o, cds)) => (0..m).map(|j| interp_closed(o, j as f64 * ds / cds).clamp(-w[j], w[j])).collect(),
            };
            solve_min_curvature(&centre, &left, &mut off, &w, if m == n { 4000 } else { 3000 });
            coarse = Some((off, ds));
        }
        let (off, _) = coarse.expect("at least one level");
        Self::from_offsets(track, off)
    }

    /// A line from per-station offsets.
    pub fn from_offsets(track: &Track, offsets: Vec<f64>) -> Self {
        let st = track.stations();
        let n = st.len();
        assert_eq!(offsets.len(), n, "one offset per station");
        let points: Vec<Vec3> = st
            .iter()
            .zip(&offsets)
            .map(|(s, &o)| {
                // Left is horizontal; banking raises the left edge.
                let p = s.centre + s.left * o;
                Vec3::new(p.x, p.y, s.centre.z + o * s.bank.tan())
            })
            .collect();
        let at = |i: isize| points[i.rem_euclid(n as isize) as usize];
        let horiz = |v: Vec3| Vec3::new(v.x, v.y, 0.0);
        let mut tangents = Vec::with_capacity(n);
        let mut curvature = Vec::with_capacity(n);
        // Curvature from the circle through points K stations either side:
        // smooth enough for speeds without blurring a hairpin (K = 3 m).
        const K: isize = 3;
        for i in 0..n as isize {
            let (a, b, c) = (horiz(at(i - K)), horiz(at(i)), horiz(at(i + K)));
            tangents.push((c - a).try_normalize().unwrap_or(Vec3::new(1.0, 0.0, 0.0)));
            let (u, v) = (b - a, c - b);
            let cross = u.x * v.y - u.y * v.x;
            let denom = u.length() * v.length() * (c - a).length();
            curvature.push(if denom > 0.0 { 2.0 * cross / denom } else { 0.0 });
        }
        let mut distance = Vec::with_capacity(n);
        let mut d = 0.0;
        for i in 0..n {
            distance.push(d);
            d += (horiz(at(i as isize + 1)) - horiz(at(i as isize))).length();
        }
        // Grade and vertical curvature over V stations either side (the
        // track's height is smooth over a few metres; shorter is noise).
        const V: isize = 5;
        let run = |a: isize, b: isize| (horiz(at(b)) - horiz(at(a))).length().max(1e-6);
        let mut grade = Vec::with_capacity(n);
        let mut vertical_curvature = Vec::with_capacity(n);
        for i in 0..n as isize {
            let (h0, h1) = (run(i - V, i), run(i, i + V));
            let (g0, g1) = ((at(i).z - at(i - V).z) / h0, (at(i + V).z - at(i).z) / h1);
            let g = (at(i + V).z - at(i - V).z) / (h0 + h1);
            grade.push(g);
            vertical_curvature.push((g1 - g0) / (0.5 * (h0 + h1)) * (1.0 + g * g).powf(-1.5));
        }
        let bank = st.iter().map(|s| s.bank).collect();
        Self { offsets, points, tangents, curvature, distance, grade, vertical_curvature, bank, length: d }
    }

    /// Length of the segment from station `i` to the next [m].
    pub fn segment(&self, i: usize) -> f64 {
        let n = self.distance.len();
        if i + 1 < n {
            self.distance[i + 1] - self.distance[i]
        } else {
            self.length - self.distance[n - 1]
        }
    }

    /// Target speeds on this line. `power(v)` is the acceleration the
    /// engine can give at `v` [m/s^2] before drag; `drag(v)` is the
    /// deceleration from drag and rolling resistance at `v`.
    pub fn speed_profile(&self, grip: &GripLimits, power: impl Fn(f64) -> f64, drag: impl Fn(f64) -> f64) -> SpeedProfile {
        let n = self.curvature.len();
        let cos = |i: usize| 1.0 / (1.0 + self.grade[i] * self.grade[i]).sqrt();
        // Normal load at speed v over g (1 on level ground), at least 5 %.
        // Downforce presses down like a dip: v^2 (k_v + downforce).
        let press = |i: usize| self.vertical_curvature[i] + grip.downforce;
        let load = |i: usize, v: f64| (cos(i) + v * v * press(i) / GRAVITY).max(MIN_LOAD);
        // Banking into the corner: a left-hand bend has k > 0, and a
        // positive bank raises the left edge, leaning away from it.
        let into = |i: usize| (-self.bank[i] * self.curvature[i].signum()).sin();
        let lateral = |i: usize, v: f64| (grip.lateral * load(i, v) + GRAVITY * into(i)).max(MIN_LOAD * grip.lateral);
        let corner: Vec<f64> = (0..n)
            .map(|i| {
                // v^2 |k| = lateral grip at v, solved for v (unless the
                // dip's or the downforce's load grows faster than the
                // corner's demand).
                let k = self.curvature[i].abs().max(1e-6);
                let denom = k - grip.lateral * press(i) / GRAVITY;
                let rhs = grip.lateral * cos(i) + GRAVITY * into(i);
                let v = if denom > 0.0 && rhs > 0.0 { (rhs / denom).sqrt() } else { grip.top_speed };
                // Where the load floor applies, the floor sets the limit.
                v.min((lateral(i, v) / k).sqrt()).min(grip.top_speed)
            })
            .collect();
        // Share of the longitudinal grip left at speed v at station i.
        let ellipse = |i: usize, v: f64| {
            let used = (v * v * self.curvature[i].abs() / lateral(i, v)).min(1.0);
            (1.0 - used * used).sqrt()
        };
        // Gravity along the line, positive uphill [m/s^2].
        let climb = |i: usize| GRAVITY * self.grade[i] * cos(i);
        let mut v = corner.clone();
        // Backward (braking), twice round so it wraps.
        for step in 0..2 * n {
            let i = (2 * n - 1 - step) % n;
            let j = (i + 1) % n;
            let a = grip.braking * load(j, v[j]) * ellipse(j, v[j]) + drag(v[j]) + climb(i);
            v[i] = v[i].min((v[j] * v[j] + 2.0 * a.max(0.0) * self.segment(i)).sqrt());
        }
        // Forward (traction and power).
        for step in 0..2 * n {
            let i = step % n;
            let j = (i + 1) % n;
            let a = (grip.traction * load(i, v[i]) * ellipse(i, v[i])).min(power(v[i])) - drag(v[i]) - climb(i);
            v[j] = v[j].min((v[i] * v[i] + 2.0 * a.max(0.0) * self.segment(i)).sqrt());
        }
        let accel = (0..n).map(|i| (v[(i + 1) % n].powi(2) - v[i].powi(2)) / (2.0 * self.segment(i).max(1e-6))).collect();
        SpeedProfile { speed: v, accel }
    }

    /// Sum of squared curvature times segment length [1/m]: what the
    /// minimum-curvature line minimises (in its discrete form).
    pub fn curvature_energy(&self) -> f64 {
        (0..self.curvature.len()).map(|i| self.curvature[i].powi(2) * self.segment(i)).sum()
    }
}

/// Centreline point, left vector and half width at distance `s` [m],
/// linear between stations (left renormalised).
fn sample_station(track: &Track, s: f64) -> (Vec3, Vec3, f64) {
    let st = track.stations();
    let n = st.len();
    let u = s / (track.length() / n as f64);
    let i = u.floor();
    let f = u - i;
    let (a, b) = (st[i as usize % n], st[(i as usize + 1) % n]);
    let left = (a.left * (1.0 - f) + b.left * f).try_normalize().unwrap_or(a.left);
    (a.centre * (1.0 - f) + b.centre * f, left, a.half_width * (1.0 - f) + b.half_width * f)
}

/// Linear interpolation in a closed sequence at fractional index `u`.
pub(crate) fn interp_closed(v: &[f64], u: f64) -> f64 {
    let n = v.len();
    let u = u.rem_euclid(n as f64);
    let i = u.floor();
    let f = u - i;
    let i = i as usize % n;
    v[i] * (1.0 - f) + v[(i + 1) % n] * f
}

/// Projected SOR on `sum |p[j-1] - 2 p[j] + p[j+1]|^2` (horizontal) with
/// `p[j] = centre[j] + off[j] left[j]` and `|off[j]| <= w[j]`, closed loop.
fn solve_min_curvature(centre: &[Vec3], left: &[Vec3], off: &mut [f64], w: &[f64], max_sweeps: usize) {
    let m = off.len();
    let idx = |j: isize| j.rem_euclid(m as isize) as usize;
    let p = |off: &[f64], j: isize| {
        let k = idx(j);
        let q = centre[k] + left[k] * off[k];
        (q.x, q.y)
    };
    const OMEGA: f64 = 1.7;
    for _ in 0..max_sweeps {
        let mut biggest: f64 = 0.0;
        for j in 0..m as isize {
            let k = idx(j);
            // Second differences centred on j-1, j and j+1.
            let e = |c: isize| {
                let (a, b, d) = (p(off, c - 1), p(off, c), p(off, c + 1));
                (a.0 - 2.0 * b.0 + d.0, a.1 - 2.0 * b.1 + d.1)
            };
            let (em, e0, ep) = (e(j - 1), e(j), e(j + 1));
            let l = left[k];
            let g = l.x * (em.0 - 2.0 * e0.0 + ep.0) + l.y * (em.1 - 2.0 * e0.1 + ep.1);
            let hess = 6.0 * (l.x * l.x + l.y * l.y);
            let new = (off[k] - OMEGA * g / hess).clamp(-w[k], w[k]);
            biggest = biggest.max((new - off[k]).abs());
            off[k] = new;
        }
        if biggest < 1e-7 {
            break;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Track;
    use std::path::Path;

    fn apex_park() -> Track {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        Track::load(&data, "tracks/apex_park.toml").expect("track")
    }

    fn grip(g: f64) -> GripLimits {
        GripLimits { lateral: g * 9.81, braking: g * 9.81, traction: 0.6 * g * 9.81, top_speed: 60.0, downforce: 0.0 }
    }

    /// The optimised line stays inside its band, uses it (touches both
    /// sides), and bends less than the centreline.
    #[test]
    fn minimum_curvature_line_is_inside_and_straighter() {
        let track = apex_park();
        let w = 3.8;
        let line = RacingLine::minimum_curvature(&track, 5.0 - w); // 10 m wide: inset 1.2 m
        let centre = RacingLine::centreline(&track);
        let max_off = line.offsets.iter().fold(0.0f64, |a, o| a.max(o.abs()));
        let at_edge = line.offsets.iter().filter(|o| o.abs() > w - 0.01).count();
        let (e_line, e_centre) = (line.curvature_energy(), centre.curvature_energy());
        let k_max = |l: &RacingLine| l.curvature.iter().fold(0.0f64, |a, k| a.max(k.abs()));
        println!(
            "curvature energy {e_line:.4} vs centreline {e_centre:.4}; tightest radius {:.1} vs {:.1} m; {at_edge} stations at the edge; length {:.1} vs {:.1} m",
            1.0 / k_max(&line),
            1.0 / k_max(&centre),
            line.length,
            centre.length
        );
        assert!(max_off <= w + 1e-12, "line {max_off} m off the centreline");
        assert!(line.offsets.iter().any(|&o| o > w - 0.01) && line.offsets.iter().any(|&o| o < -w + 0.01), "line does not use the width");
        // Apex Park's hairpins leave little room (radius 17.5 -> 17.2 m on
        // the line: it trades a little there for much straighter esses), so
        // the whole-lap energy falls by ~20 %, the esses' peak by far more.
        assert!(e_line < 0.85 * e_centre, "curvature energy {e_line} vs centreline {e_centre}");
        let esses = |l: &RacingLine| l.curvature[860..1010].iter().fold(0.0f64, |a, k| a.max(k.abs()));
        println!("esses (s 860-1010 m) tightest radius {:.0} vs {:.0} m", 1.0 / esses(&line), 1.0 / esses(&centre));
        assert!(esses(&line) < 0.5 * esses(&centre), "esses not straightened");
        // Smooth: no kinks from the solver (curvature changes slowly).
        let n = line.curvature.len();
        let jump = (0..n).map(|i| (line.curvature[(i + 1) % n] - line.curvature[i]).abs()).fold(0.0, f64::max);
        assert!(jump < 0.01, "curvature jumps {jump} 1/m between stations");
    }

    /// The solver reaches the optimum: no feasible nudge of the offsets
    /// lowers the objective (first-order check against finite differences).
    #[test]
    fn solver_reaches_a_constrained_minimum() {
        let track = apex_park();
        let w = 3.8;
        let line = RacingLine::minimum_curvature(&track, 5.0 - w); // 10 m wide: inset 1.2 m
        let st = track.stations();
        let (centre, left): (Vec<Vec3>, Vec<Vec3>) = st.iter().map(|s| (s.centre, s.left)).unzip();
        let objective = |off: &[f64]| {
            let m = off.len();
            let p = |j: usize| centre[j % m] + left[j % m] * off[j % m];
            (0..m)
                .map(|j| {
                    let (a, b, c) = (p(j + m - 1), p(j), p(j + 1));
                    (a.x - 2.0 * b.x + c.x).powi(2) + (a.y - 2.0 * b.y + c.y).powi(2)
                })
                .sum::<f64>()
        };
        let base = objective(&line.offsets);
        let mut worst_gain: f64 = 0.0;
        for k in (0..st.len()).step_by(7) {
            for d in [-0.01, 0.01] {
                let mut o = line.offsets.clone();
                o[k] = (o[k] + d).clamp(-w, w);
                worst_gain = worst_gain.max(base - objective(&o));
            }
        }
        // Smoother lines than this one by 1e-9 of the objective are noise.
        assert!(worst_gain < 1e-9 * base.max(1e-9) + 1e-12, "a nudge lowers the objective by {worst_gain:e} of {base:e}");
    }

    /// The profile never asks for more lateral grip or harder braking than
    /// given, and the optimised line is predicted faster than the centreline.
    #[test]
    fn speed_profile_respects_grip_and_braking() {
        let track = apex_park();
        let line = RacingLine::minimum_curvature(&track, 1.2);
        let g = grip(1.0);
        let prof = line.speed_profile(&g, |v| 80e3 / (500.0 * v.max(1.0)), |v| 0.5 * 1.2 * 0.55 * v * v / 500.0);
        let n = prof.speed.len();
        for i in 0..n {
            let v = prof.speed[i];
            // Lateral never above the grip, with the load from the hills
            // and the help (or not) from the banking.
            let load = (1.0 + v * v * line.vertical_curvature[i] / GRAVITY).max(MIN_LOAD);
            let bank = GRAVITY * (-line.bank[i] * line.curvature[i].signum()).sin();
            let limit = g.lateral * load + bank;
            assert!(v * v * line.curvature[i].abs() <= limit * (1.0 + 1e-6) + 1e-9, "station {i}: {v} m/s on k {}", line.curvature[i]);
            // Never decelerating faster than braking (with the load) plus
            // drag plus the climb.
            let a = prof.accel[i];
            let most = g.braking * load.max(1.2) + 0.5 * 1.2 * 0.55 * 60.0 * 60.0 / 500.0 + GRAVITY * line.grade[i].max(0.0) + 0.5;
            assert!(a >= -most, "station {i}: {a} m/s^2");
            assert!(v <= g.top_speed + 1e-9);
        }
        let t = prof.lap_time(&line);
        let centre = RacingLine::centreline(&track);
        let tc = centre.speed_profile(&g, |v| 80e3 / (500.0 * v.max(1.0)), |v| 0.5 * 1.2 * 0.55 * v * v / 500.0).lap_time(&centre);
        println!("predicted flying lap at 1.0 g: racing line {t:.2} s, centreline {tc:.2} s");
        assert!(t < tc - 1.0, "racing line {t:.2} s not faster than centreline {tc:.2} s");
        // More grip, faster.
        let t2 = line.speed_profile(&grip(1.2), |v| 80e3 / (500.0 * v.max(1.0)), |v| 0.5 * 1.2 * 0.55 * v * v / 500.0).lap_time(&line);
        assert!(t2 < t);
    }

    /// The centreline as a line reproduces the track's own geometry.
    #[test]
    fn centreline_line_matches_the_track() {
        let track = apex_park();
        let line = RacingLine::centreline(&track);
        assert!((line.length / track.length() - 1.0).abs() < 1e-3, "{} vs {}", line.length, track.length());
        let worst = line
            .curvature
            .iter()
            .zip(track.stations())
            .map(|(k, s)| (k - s.curvature).abs())
            .fold(0.0, f64::max);
        assert!(worst < 2e-3, "curvature differs by {worst} 1/m");
    }

    /// A circle of radius `r` [m] sampled every metre, flat and unbanked.
    fn ring(r: f64) -> RacingLine {
        let n = (std::f64::consts::TAU * r).round() as usize;
        let ds = std::f64::consts::TAU * r / n as f64;
        RacingLine {
            offsets: vec![0.0; n],
            points: vec![Vec3::ZERO; n],
            tangents: vec![Vec3::new(1.0, 0.0, 0.0); n],
            curvature: vec![1.0 / r; n],
            distance: (0..n).map(|i| i as f64 * ds).collect(),
            grade: vec![0.0; n],
            vertical_curvature: vec![0.0; n],
            bank: vec![0.0; n],
            length: n as f64 * ds,
        }
    }

    /// Hills and banking: a crest (the road falling away) lowers the corner
    /// speed, a dip raises it, banking into the corner raises it and
    /// banking away lowers it; the flat circle is sqrt(mu g r).
    #[test]
    fn crests_dips_and_banking_change_the_corner_speed() {
        let g = grip(1.0);
        let speed = |line: &RacingLine| line.speed_profile(&g, |_| 50.0, |_| 0.0).speed[0];
        let flat = ring(50.0);
        let v_flat = speed(&flat);
        assert!((v_flat - (g.lateral * 50.0).sqrt()).abs() < 1e-9, "{v_flat}");
        let with = |f: &dyn Fn(&mut RacingLine)| {
            let mut l = ring(50.0);
            f(&mut l);
            speed(&l)
        };
        // Crest radius 300 m: v^2 / 50 = mu (g - v^2 / 300).
        let crest = with(&|l| l.vertical_curvature.fill(-1.0 / 300.0));
        let expected = (g.lateral / (1.0 / 50.0 + g.lateral / GRAVITY / 300.0)).sqrt();
        assert!((crest - expected).abs() < 1e-6 && crest < v_flat, "crest {crest} vs {expected}");
        let dip = with(&|l| l.vertical_curvature.fill(1.0 / 300.0));
        assert!(dip > v_flat, "dip {dip}");
        // The circle turns left (k > 0); a negative bank raises the right
        // (outer) edge: banked into the corner.
        let into = with(&|l| l.bank.fill(-5f64.to_radians()));
        let away = with(&|l| l.bank.fill(5f64.to_radians()));
        assert!(into > v_flat && away < v_flat, "into {into}, away {away}, flat {v_flat}");
        assert!((into * into / 50.0 - (g.lateral + GRAVITY * 5f64.to_radians().sin())).abs() < 1e-6);
    }

    /// Braking from 50 m/s to a hairpin: uphill the braking zone is shorter,
    /// downhill longer, by the share of g along the slope.
    #[test]
    fn grade_helps_braking_uphill() {
        let g = grip(1.0);
        let braking_zone = |grade: f64| {
            let mut line = ring(2000.0);
            // A tight spot at the end of a long straight-ish arc.
            let n = line.curvature.len();
            for k in n - 20..n {
                line.curvature[k] = 1.0 / 20.0;
            }
            line.grade.fill(grade);
            let prof = line.speed_profile(&GripLimits { top_speed: 50.0, ..g }, |_| 50.0, |_| 0.0);
            // Count back from the hairpin while the car is still braking.
            prof.speed[..n - 20].iter().rev().take_while(|&&v| v < 49.99).count()
        };
        let (level, up, down) = (braking_zone(0.0), braking_zone(0.1), braking_zone(-0.1));
        assert!(up < level && level < down, "braking zone up {up}, level {level}, down {down} m");
        // v^2 = 2 a d: the zone scales with 1 / a.
        let ratio = down as f64 / up as f64;
        let expected = (g.braking + 0.0995 * GRAVITY) / (g.braking - 0.0995 * GRAVITY);
        assert!((ratio / expected - 1.0).abs() < 0.1, "{ratio} vs {expected}");
    }
}
