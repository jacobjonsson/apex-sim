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
//! usual first approximation and it is robust; [`RacingLine::minimum_time`]
//! (APE-232) refines it corner by corner.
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
//! **Axles** ([`GripLimits::front`], [`GripLimits::rear`], APE-215). Each
//! axle carries its own load: its share of the weight (pressed down or
//! lifted by the hills like the whole car) plus its own downforce, which
//! grows a little with speed as the car squats (an aero map). Downforce
//! presses the tires down exactly as a dip's vertical curvature does, so
//! it enters the limits the same way: more grip with speed. An axle's grip
//! is its load times the tires' friction at that load, which falls as the
//! load rises (load sensitivity), so doubling the load less than doubles
//! the grip. Cornering takes each axle's share of the lateral force (the
//! weight's), so the axle with the least grip for its share sets the
//! limit: a car with its downforce further back than its weight runs out
//! of front grip at speed. Accelerating moves load from the front axle to
//! the rear and braking moves it forward ([`GripLimits::transfer`]), and
//! each axle's friction ellipse takes its lateral share first: what is
//! left drives (the driven axles) or brakes (both, each as much as it
//! can), and neither may leave an axle without the grip for its lateral
//! share (driving out of a corner unloads the front, braking into one the
//! rear).
//!
//! **Crests** ([`GripLimits::crest`]): over a short crest the body's
//! momentum lifts it off its springs, so the tires unload more than the
//! quasi-static `v^2 k_v` says; the profile counts on that much more
//! unloading.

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

/// What the car can do, for [`RacingLine::speed_profile`]. The three
/// accelerations are at the car's weight on level ground (each axle's
/// load 1); see the module docs for how load changes them.
#[derive(Debug, Clone, Copy)]
pub struct GripLimits {
    /// Lateral acceleration with no longitudinal demand [m/s^2].
    pub lateral: f64,
    /// Braking deceleration with no lateral demand [m/s^2].
    pub braking: f64,
    /// Driving acceleration the driven tires allow at their static load
    /// with no lateral demand [m/s^2] (before the load the acceleration
    /// itself moves onto them).
    pub traction: f64,
    /// Speed cap [m/s].
    pub top_speed: f64,
    /// The axles: downforce and load sensitivity.
    pub front: AxleGrip,
    pub rear: AxleGrip,
    /// Share of the weight on the front axle [-]: how braking counts the
    /// two axles' grip.
    pub weight_front: f64,
    /// Share of the drive from the front axle's grip [-]: 0 rear drive, 1
    /// front drive, `weight_front` all-wheel drive.
    pub drive_front: f64,
    /// Over a crest the tires unload this many times what the vertical
    /// curvature says (1: quasi-static) [-].
    pub crest: f64,
    /// Longitudinal load transfer: the CG's height over the wheelbase [-].
    /// Accelerating at a moves `transfer a / g` of the weight from the
    /// front axle to the rear (0: none).
    pub transfer: f64,
    /// The front axle's share of the braking force, fixed by the brakes'
    /// balance (APE-442); None: the axles share it as their grip allows,
    /// an ideal balance no car's brakes give. With a fixed balance, an
    /// axle whose ellipse has little left after its lateral share (the
    /// rear, unloaded by the braking, into a corner) limits the braking.
    pub brake_front: Option<f64>,
}

/// One axle, for [`GripLimits`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AxleGrip {
    /// Downforce on the axle per unit of the mass it carries (its share
    /// of the weight), over speed squared, at low speed [1/m]: at speed v
    /// its tires are pressed down by an extra `downforce v^2` [m/s^2].
    pub downforce: f64,
    /// The downforce grows with speed by this [s^2/m^2]: times
    /// `1 + growth v^2` (the car squats nearer the ground; 0 without an
    /// aero map).
    pub growth: f64,
    /// The tires' load sensitivity [-]: at `load` times the axle's static
    /// load their friction is `1 + sensitivity (load - 1)` times the
    /// static friction (negative for real tires; 0: friction regardless).
    pub sensitivity: f64,
}

impl AxleGrip {
    /// No downforce, friction regardless of load.
    pub const PLAIN: Self = Self { downforce: 0.0, growth: 0.0, sensitivity: 0.0 };

    /// Downforce per unit mass at speed `v` [m/s^2].
    pub fn downforce_at(&self, v: f64) -> f64 {
        self.downforce * (1.0 + self.growth * v * v) * v * v
    }

    /// The axle's grip at `load` times its static load, over its grip at
    /// the static load [-] (the friction never below a fifth of static).
    pub fn grip(&self, load: f64) -> f64 {
        load * (1.0 + self.sensitivity * (load - 1.0)).max(0.2)
    }
}

impl GripLimits {
    /// One grip level for the whole car (both axles alike, friction
    /// regardless of load, rear drive, quasi-static crests, no load
    /// transfer), with
    /// `downforce` per unit mass over v^2 on both axles [1/m].
    pub fn uniform(lateral: f64, braking: f64, traction: f64, top_speed: f64, downforce: f64) -> Self {
        let axle = AxleGrip { downforce, ..AxleGrip::PLAIN };
        Self { lateral, braking, traction, top_speed, front: axle, rear: axle, weight_front: 0.5, drive_front: 0.0, crest: 1.0, transfer: 0.0, brake_front: None }
    }

    /// Each axle's load at station `i` of `line` at speed `v`, over its
    /// static load [-] (at least `MIN_LOAD`).
    pub fn loads(&self, line: &RacingLine, i: usize, v: f64) -> [f64; 2] {
        let cos = 1.0 / (1.0 + line.grade[i] * line.grade[i]).sqrt();
        let kv = line.vertical_curvature[i];
        let kv = if kv < 0.0 { kv * self.crest } else { kv };
        let body = cos + v * v * kv / GRAVITY;
        [self.front, self.rear].map(|a| (body + a.downforce_at(v) / GRAVITY).max(MIN_LOAD))
    }

    /// The lateral acceleration the tires allow at station `i` of `line`
    /// at speed `v` [m/s^2], with the banking's help (or not): each axle
    /// takes its share of the cornering force, so the weaker one for its
    /// load sets it.
    pub fn lateral_at(&self, line: &RacingLine, i: usize, v: f64) -> f64 {
        let [f, r] = self.loads(line, i, v);
        let into = (-line.bank[i] * line.curvature[i].signum()).sin();
        (self.lateral * self.front.grip(f).min(self.rear.grip(r)) + GRAVITY * into).max(MIN_LOAD * self.lateral)
    }

    /// The lateral acceleration the tires must give at station `i` at
    /// speed `v` [m/s^2]: the corner's, less the banking's help.
    fn demand(&self, line: &RacingLine, i: usize, v: f64) -> f64 {
        let into = (-line.bank[i] * line.curvature[i].signum()).sin();
        (v * v * line.curvature[i].abs() - GRAVITY * into).max(0.0)
    }

    /// [`Self::loads`] with the car accelerating at `a` [m/s^2] (braking:
    /// negative): the transfer from one axle to the other.
    fn loads_at(&self, line: &RacingLine, i: usize, v: f64, a: f64) -> [f64; 2] {
        let [f, r] = self.loads(line, i, v);
        let moved = self.transfer * a / GRAVITY;
        [(f - moved / self.weight_front).max(MIN_LOAD), (r + moved / (1.0 - self.weight_front)).max(MIN_LOAD)]
    }

    /// What each axle has left for driving or braking at `loads` with the
    /// lateral acceleration `ay` [-]: its grip times the share of its
    /// friction ellipse the lateral share leaves; None when an axle has
    /// not the grip for its lateral share.
    fn left(&self, loads: [f64; 2], ay: f64) -> Option<[f64; 2]> {
        let mut out = [0.0; 2];
        for (k, axle) in [self.front, self.rear].iter().enumerate() {
            let grip = axle.grip(loads[k]);
            let used = ay / (self.lateral * grip);
            if used > 1.0 + 1e-9 {
                return None;
            }
            out[k] = grip * (1.0 - used.min(1.0).powi(2)).sqrt();
        }
        Some(out)
    }

    /// The largest `a` in [0, `hi`] with `ok(a)` (false at 0: 0), by
    /// halving: `ok` holds up to a point and not past it.
    fn largest(hi: f64, ok: impl Fn(f64) -> bool) -> f64 {
        if !ok(0.0) {
            return 0.0;
        }
        if ok(hi) {
            return hi;
        }
        let (mut lo, mut hi) = (0.0, hi);
        for _ in 0..30 {
            let mid = 0.5 * (lo + hi);
            if ok(mid) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    }

    /// The braking deceleration the tires allow at station `i` of `line`
    /// at speed `v` [m/s^2]: each axle brakes with what its ellipse has
    /// left after its lateral share, at the loads the braking itself
    /// moves (the front's up, the rear's down), and neither runs out of
    /// lateral grip. With a fixed balance ([`Self::brake_front`]) each
    /// axle must also have room for its share of the braking force.
    pub fn braking_at(&self, line: &RacingLine, i: usize, v: f64) -> f64 {
        let ay = self.demand(line, i, v);
        let wf = self.weight_front;
        Self::largest(4.0 * self.braking, |b| {
            self.left(self.loads_at(line, i, v, -b), ay).is_some_and(|[f, r]| match self.brake_front {
                Some(bf) => bf * b <= self.braking * wf * f && (1.0 - bf) * b <= self.braking * (1.0 - wf) * r,
                None => b <= self.braking * (wf * f + (1.0 - wf) * r),
            })
        })
    }

    /// The driving acceleration the tires allow at station `i` of `line`
    /// at speed `v` [m/s^2] (before the engine's power and drag): the
    /// driven axles drive with what their ellipses have left after their
    /// lateral shares, at the loads the acceleration moves (the rear's up,
    /// the front's down), and neither axle runs out of lateral grip.
    pub fn traction_at(&self, line: &RacingLine, i: usize, v: f64) -> f64 {
        let ay = self.demand(line, i, v);
        let df = self.drive_front;
        Self::largest(4.0 * self.traction, |a| {
            self.left(self.loads_at(line, i, v, a), ay).is_some_and(|[f, r]| a <= self.traction * (df * f + (1.0 - df) * r))
        })
    }

    /// The highest speed station `i` of `line` can be taken at, from the
    /// lateral grip alone [m/s]: the lowest at which the corner asks for
    /// all of it, or the speed cap if it never does.
    pub(crate) fn corner_speed(&self, line: &RacingLine, i: usize) -> f64 {
        let k = line.curvature[i].abs().max(1e-6);
        let spare = |v: f64| self.lateral_at(line, i, v) - v * v * k;
        // Up from rest in 1 m/s steps to the first speed it runs out at,
        // then halve the interval.
        let mut lo: f64 = 0.0;
        while lo < self.top_speed && spare((lo + 1.0).min(self.top_speed)) > 0.0 {
            lo = (lo + 1.0).min(self.top_speed);
        }
        if lo >= self.top_speed {
            return self.top_speed;
        }
        let mut hi = (lo + 1.0).min(self.top_speed);
        for _ in 0..40 {
            let mid = 0.5 * (lo + hi);
            if spare(mid) > 0.0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    }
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
        Self::minimum_curvature_within(track, inset, &[])
    }

    /// As [`Self::minimum_curvature`], with the band widened at station
    /// `i` by `widen[i]` [m], [right, left]: where the line may run onto a
    /// kerb (APE-377). Empty: nowhere, the same line as
    /// [`Self::minimum_curvature`] to the bit.
    pub fn minimum_curvature_within(track: &Track, inset: f64, widen: &[[f64; 2]]) -> Self {
        let st = track.stations();
        let n = st.len();
        assert!(widen.is_empty() || widen.len() == n, "one widening per station");
        let length = track.length();
        let band = |half_width: f64| (half_width - inset).max(0.0);
        let sides: [Vec<f64>; 2] = std::array::from_fn(|side| widen.iter().map(|w| w[side]).collect());
        // How much wider on `side` at fractional station `u` [m].
        let wider = |u: f64, side: usize| if widen.is_empty() { 0.0 } else { interp_closed(&sides[side], u) };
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
            let u = |j: usize| j as f64 * ds / fine_ds;
            let lo: Vec<f64> = (0..m).map(|j| -(w[j] + wider(u(j), 0))).collect();
            let hi: Vec<f64> = (0..m).map(|j| w[j] + wider(u(j), 1)).collect();
            let mut off: Vec<f64> = match &coarse {
                None => vec![0.0; m],
                Some((o, cds)) => (0..m).map(|j| interp_closed(o, j as f64 * ds / cds).clamp(lo[j], hi[j])).collect(),
            };
            solve_min_curvature(&centre, &left, &mut off, &lo, &hi, if m == n { 4000 } else { 3000 });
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
        let points: Vec<Vec3> = st.iter().zip(&offsets).map(|(s, &o)| line_point(s, o)).collect();
        let (tangents, curvature) = (0..n).map(|i| turn_at(&points, i)).unzip();
        let mut distance = Vec::with_capacity(n);
        let mut d = 0.0;
        for i in 0..n {
            distance.push(d);
            d += run_at(&points, i);
        }
        let (grade, vertical_curvature) = (0..n).map(|i| slope_at(&points, i)).unzip();
        let bank = st.iter().zip(&offsets).map(|(s, &o)| s.bank_at(o)).collect();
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
        let mut v: Vec<f64> = (0..n).map(|i| grip.corner_speed(self, i)).collect();
        // Backward (braking), twice round so it wraps.
        for step in 0..2 * n {
            let i = (2 * n - 1 - step) % n;
            v[i] = v[i].min(self.braked(grip, &drag, i, v[(i + 1) % n], self.segment(i)));
        }
        // Forward (traction and power).
        for step in 0..2 * n {
            let i = step % n;
            let j = (i + 1) % n;
            v[j] = v[j].min(self.driven(grip, &power, &drag, i, v[i], self.segment(i)));
        }
        let accel = (0..n).map(|i| (v[(i + 1) % n].powi(2) - v[i].powi(2)) / (2.0 * self.segment(i).max(1e-6))).collect();
        SpeedProfile { speed: v, accel }
    }

    /// The backward pass's step: the highest speed at station `i` from
    /// which the car can brake to `v_next` at the next station, `seg` [m]
    /// on (braking, drag and the climb).
    pub(crate) fn braked(&self, grip: &GripLimits, drag: &impl Fn(f64) -> f64, i: usize, v_next: f64, seg: f64) -> f64 {
        let j = (i + 1) % self.curvature.len();
        let a = grip.braking_at(self, j, v_next) + drag(v_next) + self.climb(i);
        (v_next * v_next + 2.0 * a.max(0.0) * seg).sqrt()
    }

    /// The forward pass's step: the highest speed at the next station
    /// from `v` at station `i`, `seg` [m] on (traction and power, less
    /// drag and the climb).
    pub(crate) fn driven(&self, grip: &GripLimits, power: &impl Fn(f64) -> f64, drag: &impl Fn(f64) -> f64, i: usize, v: f64, seg: f64) -> f64 {
        let a = grip.traction_at(self, i, v).min(power(v)) - drag(v) - self.climb(i);
        (v * v + 2.0 * a.max(0.0) * seg).sqrt()
    }

    /// Gravity along the line at station `i`, positive uphill [m/s^2].
    fn climb(&self, i: usize) -> f64 {
        GRAVITY * self.grade[i] / (1.0 + self.grade[i] * self.grade[i]).sqrt()
    }

    /// Sum of squared curvature times segment length [1/m]: what the
    /// minimum-curvature line minimises (in its discrete form).
    pub fn curvature_energy(&self) -> f64 {
        (0..self.curvature.len()).map(|i| self.curvature[i].powi(2) * self.segment(i)).sum()
    }
}

/// The line point at `offset` [m] left of station `s`'s centre: left is
/// horizontal, banking raises the left edge.
pub(crate) fn line_point(s: &crate::Station, offset: f64) -> Vec3 {
    let p = s.centre + s.left * offset;
    Vec3::new(p.x, p.y, s.centre.z + s.surface_rise(offset))
}

/// Curvature from the circle through points this many stations either
/// side: smooth enough for speeds without blurring a hairpin (3 m).
pub(crate) const TURN_SPAN: usize = 3;
/// Grade and vertical curvature over this many stations either side (the
/// track's height is smooth over a few metres; shorter is noise).
pub(crate) const SLOPE_SPAN: usize = 5;

fn horiz(v: Vec3) -> Vec3 {
    Vec3::new(v.x, v.y, 0.0)
}

fn point_at(points: &[Vec3], i: isize) -> Vec3 {
    points[i.rem_euclid(points.len() as isize) as usize]
}

/// Unit horizontal tangent and horizontal curvature [1/m] of the closed
/// line through `points` at station `i`.
pub(crate) fn turn_at(points: &[Vec3], i: usize) -> (Vec3, f64) {
    let (i, k) = (i as isize, TURN_SPAN as isize);
    let (a, b, c) = (horiz(point_at(points, i - k)), horiz(point_at(points, i)), horiz(point_at(points, i + k)));
    let tangent = (c - a).try_normalize().unwrap_or(Vec3::new(1.0, 0.0, 0.0));
    let (u, v) = (b - a, c - b);
    let cross = u.x * v.y - u.y * v.x;
    let denom = u.length() * v.length() * (c - a).length();
    (tangent, if denom > 0.0 { 2.0 * cross / denom } else { 0.0 })
}

/// Horizontal length from station `i` to the next [m].
pub(crate) fn run_at(points: &[Vec3], i: usize) -> f64 {
    let i = i as isize;
    (horiz(point_at(points, i + 1)) - horiz(point_at(points, i))).length()
}

/// Grade [-] and vertical curvature [1/m] at station `i`.
pub(crate) fn slope_at(points: &[Vec3], i: usize) -> (f64, f64) {
    let (i, v) = (i as isize, SLOPE_SPAN as isize);
    let at = |k: isize| point_at(points, k);
    let run = |a: isize, b: isize| (horiz(at(b)) - horiz(at(a))).length().max(1e-6);
    let (h0, h1) = (run(i - v, i), run(i, i + v));
    let (g0, g1) = ((at(i).z - at(i - v).z) / h0, (at(i + v).z - at(i).z) / h1);
    let g = (at(i + v).z - at(i - v).z) / (h0 + h1);
    (g, (g1 - g0) / (0.5 * (h0 + h1)) * (1.0 + g * g).powf(-1.5))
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
/// `p[j] = centre[j] + off[j] left[j]` and `lo[j] <= off[j] <= hi[j]`,
/// closed loop.
fn solve_min_curvature(centre: &[Vec3], left: &[Vec3], off: &mut [f64], lo: &[f64], hi: &[f64], max_sweeps: usize) {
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
            let new = (off[k] - OMEGA * g / hess).clamp(lo[k], hi[k]);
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

    fn zandvoort() -> Track {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        Track::load(&data, "tracks/zandvoort.toml").expect("track")
    }

    fn grip(g: f64) -> GripLimits {
        GripLimits::uniform(g * 9.81, g * 9.81, 0.6 * g * 9.81, 60.0, 0.0)
    }

    /// The optimised line stays inside its band, uses it (touches both
    /// sides), and bends less than the centreline.
    #[test]
    fn minimum_curvature_line_is_inside_and_straighter() {
        let track = zandvoort();
        let inset = 1.2;
        let line = RacingLine::minimum_curvature(&track, inset);
        let centre = RacingLine::centreline(&track);
        // The band: each station's own half width (Zandvoort's is 4.8 to
        // 7.3 m) less the inset.
        let band: Vec<f64> = track.stations().iter().map(|s| (s.half_width - inset).max(0.0)).collect();
        let over = line.offsets.iter().zip(&band).fold(f64::MIN, |a, (o, w)| a.max(o.abs() - w));
        let at_edge = line.offsets.iter().zip(&band).filter(|(o, w)| o.abs() > *w - 0.01).count();
        let (e_line, e_centre) = (line.curvature_energy(), centre.curvature_energy());
        let k_max = |l: &RacingLine| l.curvature.iter().fold(0.0f64, |a, k| a.max(k.abs()));
        println!(
            "curvature energy {e_line:.4} vs centreline {e_centre:.4}; tightest radius {:.1} vs {:.1} m; {at_edge} stations at the edge; length {:.1} vs {:.1} m",
            1.0 / k_max(&line),
            1.0 / k_max(&centre),
            line.length,
            centre.length
        );
        assert!(over <= 1e-12, "line {over} m outside its band");
        let uses = |sign: f64| line.offsets.iter().zip(&band).any(|(o, w)| sign * o > w - 0.01);
        assert!(uses(1.0) && uses(-1.0), "line does not use the width");
        // Zandvoort's hairpins leave little room (Hans Ernst: radius 14 ->
        // 18 m on the line, Hugenholtz 32 -> 28 m: the line trades a
        // little there for much straighter S-bends), so the whole-lap
        // energy falls by ~24 %, the S-bends' peak by far more.
        assert!(e_line < 0.85 * e_centre, "curvature energy {e_line} vs centreline {e_centre}");
        let esses = |l: &RacingLine| l.curvature[1250..1400].iter().fold(0.0f64, |a, k| a.max(k.abs()));
        println!("S-bends (s 1250-1400 m) tightest radius {:.0} vs {:.0} m", 1.0 / esses(&line), 1.0 / esses(&centre));
        assert!(esses(&line) < 0.5 * esses(&centre), "S-bends not straightened");
        // Smooth: no kinks from the solver (curvature changes slowly).
        let n = line.curvature.len();
        let jump = (0..n).map(|i| (line.curvature[(i + 1) % n] - line.curvature[i]).abs()).fold(0.0, f64::max);
        assert!(jump < 0.01, "curvature jumps {jump} 1/m between stations");
    }

    /// The solver reaches the optimum: no feasible nudge of the offsets
    /// lowers the objective (first-order check against finite differences).
    #[test]
    fn solver_reaches_a_constrained_minimum() {
        let track = zandvoort();
        let inset = 1.2;
        let line = RacingLine::minimum_curvature(&track, inset);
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
                let w = (st[k].half_width - inset).max(0.0);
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
        let track = zandvoort();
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
        let track = zandvoort();
        let line = RacingLine::centreline(&track);
        assert!((line.length / track.length() - 1.0).abs() < 1e-3, "{} vs {}", line.length, track.length());
        // Averaged over 5 m: Zandvoort's points are 4 m apart, and through
        // its hairpins (radius 14 m) the track's spline curvature steps a
        // little from knot to knot (up to 3e-3 1/m), which the line's,
        // from its points 1 m apart, smooths.
        let n = line.curvature.len();
        let mean = |k: &dyn Fn(usize) -> f64, i: usize| (0..5).map(|j| k((i + n + j - 2) % n)).sum::<f64>() / 5.0;
        let worst = (0..n)
            .map(|i| (mean(&|j| line.curvature[j], i) - mean(&|j| track.stations()[j].curvature, i)).abs())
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
            line.curvature[n - 20..].fill(1.0 / 20.0);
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

    /// Per axle (APE-215): with the downforce on the rear only, the front
    /// sets a fast corner's speed (its load is its weight alone), so the
    /// car takes it as a car without wings would; the same downforce on
    /// both axles takes it faster. Load sensitivity costs speed where the
    /// downforce loads the tires, and a crest margin over a crest.
    #[test]
    fn the_weaker_axle_sets_the_corner_speed() {
        let speed = |g: &GripLimits, f: &dyn Fn(&mut RacingLine)| {
            let mut l = ring(300.0);
            f(&mut l);
            l.speed_profile(g, |_| 50.0, |_| 0.0).speed[0]
        };
        let flat = |_: &mut RacingLine| {};
        let plain = GripLimits { top_speed: 120.0, ..grip(1.0) };
        let v_plain = speed(&plain, &flat);
        let d = AxleGrip { downforce: 0.001, ..AxleGrip::PLAIN };
        let rear_only = GripLimits { rear: d, ..plain };
        let both = GripLimits { front: d, rear: d, ..plain };
        let (v_rear, v_both) = (speed(&rear_only, &flat), speed(&both, &flat));
        println!("ring 300 m: no wings {v_plain:.2}, rear downforce {v_rear:.2}, both {v_both:.2} m/s");
        assert!((v_rear - v_plain).abs() < 1e-6, "{v_rear} vs {v_plain}");
        assert!(v_both > v_plain + 3.0);
        // v^2 / r = mu (g + d v^2): v^2 = mu g / (1 / r - mu d).
        let expected = (plain.lateral / (1.0 / 300.0 - plain.lateral * 0.001 / GRAVITY)).sqrt();
        assert!((v_both - expected).abs() < 1e-6, "{v_both} vs {expected}");
        let sensitive = AxleGrip { sensitivity: -0.1, ..d };
        let v_sens = speed(&GripLimits { front: sensitive, rear: sensitive, ..plain }, &flat);
        assert!(v_sens < v_both - 0.5 && v_sens > v_plain, "{v_sens}");
        let crest = |l: &mut RacingLine| l.vertical_curvature.fill(-1.0 / 400.0);
        let (q, margin) = (speed(&plain, &crest), speed(&GripLimits { crest: 1.2, ..plain }, &crest));
        assert!(margin < q && q < v_plain, "crest {q}, with margin {margin}");
    }

    /// Load transfer (APE-215): driving out of a corner unloads the front,
    /// so near the corner's limit the front's spare grip, not the driven
    /// rear's, sets how hard the car can drive; braking into one unloads
    /// the rear the same way. On the level and
    /// straight, rear drive gains: a = T / (1 - T h / (L g (1 - wf))).
    #[test]
    fn load_transfer_limits_driving_and_braking_in_a_corner() {
        let mut l = ring(100.0);
        l.curvature.fill(0.0);
        let g = GripLimits { transfer: 0.1, weight_front: 0.4, traction: 0.6 * 9.81, ..grip(1.0) };
        let a = g.traction_at(&l, 0, 20.0);
        let expected = g.traction / (1.0 - 0.1 * g.traction / (GRAVITY * 0.6));
        assert!((a - expected).abs() < 1e-6, "{a} vs {expected}");
        assert!(g.braking_at(&l, 0, 20.0) > g.braking - 1e-6);
        // At the limit of the corner, nothing left either way.
        let l = ring(100.0);
        let v = (g.lateral * 100.0).sqrt();
        assert!(g.traction_at(&l, 0, v) < 1e-6 && g.braking_at(&l, 0, v) < 1e-6);
        // Just under it (1 % of the grip spare): driving moves load off
        // the front, which can spare only 1 % of its load, so it drives
        // less than the rear's ellipse alone would allow.
        let v = 0.995 * v;
        let none = GripLimits { transfer: 0.0, ..g };
        let (with, without) = (g.traction_at(&l, 0, v), none.traction_at(&l, 0, v));
        assert!(with > 0.0 && with < without, "drive {with} with transfer vs {without}");
        assert!(g.braking_at(&l, 0, v) < none.braking_at(&l, 0, v));
    }

    /// A fixed brake balance (APE-442): in a corner, braking unloads the
    /// rear, which still carries its share of the cornering force and its
    /// share of the braking, so the car brakes less than with the ideal
    /// split; on the straight, a balance matching the loads the braking
    /// itself leaves brakes as hard as the ideal one, and one too far
    /// forward less.
    #[test]
    fn a_fixed_brake_balance_brakes_less_in_a_corner() {
        let l = ring(100.0);
        let g = GripLimits { transfer: 0.12, weight_front: 0.4, ..grip(1.3) };
        let v = (0.8 * g.lateral * 100.0).sqrt();
        let ideal = g.braking_at(&l, 0, v);
        let fixed = GripLimits { brake_front: Some(0.55), ..g }.braking_at(&l, 0, v);
        assert!(fixed > 0.0 && fixed < ideal, "fixed {fixed} vs ideal {ideal}");
        let mut straight = ring(100.0);
        straight.curvature.fill(0.0);
        let ideal = g.braking_at(&straight, 0, 20.0);
        // At b = 1.3 g, 0.4 + 0.12 * 1.3 = 0.556 of the load is on the front.
        let matched = GripLimits { brake_front: Some(0.556), ..g }.braking_at(&straight, 0, 20.0);
        let forward = GripLimits { brake_front: Some(0.7), ..g }.braking_at(&straight, 0, 20.0);
        assert!((matched - ideal).abs() < 0.01 * ideal, "matched {matched} vs ideal {ideal}");
        assert!(forward < 0.95 * ideal, "too far forward {forward} vs {ideal}");
    }
}
