//! Robot drivers for `drive preview` and `drive lap`.
//!
//! Two modes:
//!
//! - **Racing line** ([`Autopilot::racing`], the default in the drive tool):
//!   a minimum-curvature line within the track width (less half the car's
//!   track and a margin) and a speed profile from the car's grip, power and
//!   drag (`apex_track::racing_line`). Steering follows the line's
//!   curvature with feedback on the lateral and heading error; pedals follow
//!   the profile with feedforward braking.
//! - **Centreline** ([`Autopilot::new`], `--centreline`): the original test
//!   harness. Pure pursuit on the centreline (or a fixed offset from it),
//!   slows for bends, well inside the car's limits, so a lap exercises the
//!   whole surface pipeline (elevation, banking, kerbs) without drama. The
//!   kerb, enveloping and near-limit tests depend on it.
//!
//! Both shift by rpm and press the starter when stalled.
//!
//! In traffic (APE-32, [`Autopilot::controls_in_traffic`]) the racing robot
//! sees every other car as [`Traffic`] (where on the lap, how far across,
//! how fast along the track, from the cars' states after the last step):
//!
//! - **Follow**: the nearest car ahead in its path (across, where that car
//!   is, within a car's width and a margin of where it means to be) caps
//!   its speed at the safe-distance speed: both braking as hard as the
//!   plan does (less 15 %), it would stop short of that car with a gap of
//!   1.5 m and 0.25 s to spare. Over that speed it brakes, closing the
//!   difference in half a second (fed forward like a braking zone).
//! - **Avoid**: a car alongside (overlapping lengthwise) pushes its line
//!   across, away from that car, to a car's width and a margin, within the
//!   track; it eases back onto the racing line once clear.
//!
//! It does not overtake yet (APE-33): stuck behind a slower car, it follows.
//!
//! Each robot in a field is its own driver (APE-34, [`Driver`]): its pace
//! (a share of the field's), its consistency (how much its speed wanders
//! from its plan, sector by sector and lap by lap), its aggression (the
//! gap it follows at) and now and then a mistake (a braking zone taken
//! too fast). All of it comes from its race number, so a replay drives it
//! the same way.

use crate::replay::CarInputs;
use apex_core::math::Vec3;
use apex_track::{GripLimits, RacingLine, SpeedProfile, Track};
use apex_vehicle::contact::BodyState;
use apex_vehicle::{CarDefinition, CarOutput, Controls, GRAVITY};
use std::sync::Arc;

/// Air density for the robot's drag estimate [kg/m^3].
const AIR_DENSITY: f64 = 1.2;

/// A racing line, its speed profile and what they were planned for.
#[derive(Debug)]
pub struct Plan {
    pub line: RacingLine,
    pub profile: SpeedProfile,
    pub grip: GripLimits,
    /// The line point is kept this far inside the track edge [m] (half
    /// the car's track and a margin).
    pub inset: f64,
    /// Full-pedal braking deceleration from the brakes alone [m/s^2].
    brake_full: f64,
}

impl Plan {
    /// Plan a minimum-curvature line on `track` for the car in `def`,
    /// cornering and braking at `pace_g` g, with the outer tires kept
    /// `margin` m inside the track edge.
    pub fn new(track: &Track, def: &CarDefinition, pace_g: f64, margin: f64) -> Self {
        let p = &def.params;
        let half_car = 0.5 * p.geometry.track_front.max(p.geometry.track_rear);
        let inset = half_car + margin;
        let line = RacingLine::minimum_curvature(track, inset);
        Self::on_line(line, def, pace_g, inset)
    }

    /// The same line with the speeds planned at `pace_g` instead (the
    /// line does not depend on the pace; only the speed profile does).
    pub fn repaced(&self, def: &CarDefinition, pace_g: f64) -> Self {
        Self::on_line(self.line.clone(), def, pace_g, self.inset)
    }

    /// The racing robot's plan ([`Autopilot::racing`] at its default pace).
    pub fn racing(track: &Track, def: &CarDefinition) -> Self {
        Self::new(track, def, Autopilot::RACING_PACE, RACING_MARGIN)
    }

    /// The same speed planning on the centreline (for comparison).
    pub fn centreline(track: &Track, def: &CarDefinition, pace_g: f64) -> Self {
        let inset = track.edge_offset_range().1;
        Self::on_line(RacingLine::centreline(track), def, pace_g, inset)
    }

    fn on_line(line: RacingLine, def: &CarDefinition, pace_g: f64, inset: f64) -> Self {
        let p = &def.params;
        let m = p.mass.mass;
        let mu = pace_g * GRAVITY;
        // Rear-drive traction: rear axle load with longitudinal transfer,
        // a = mu g (1 - wf) / (1 - mu h / L).
        let rear = 1.0 - p.mass.weight_front;
        let transfer = (pace_g * p.mass.cg_height / p.geometry.wheelbase).min(0.5);
        let traction = mu * rear / (1.0 - transfer);
        let grip = GripLimits { lateral: mu, braking: mu, traction, top_speed: 60.0 };
        // Peak engine power on the full-throttle curve, less ~10 % for the
        // driveline and the time spent shifting.
        let curve = &p.engine.torque_curve;
        let (lo, hi) = (curve[0][0], curve[curve.len() - 1][0]);
        let peak_power = (0..=200)
            .map(|k| {
                let rpm = lo + (hi - lo) * f64::from(k) / 200.0;
                torque_at(curve, rpm) * rpm * std::f64::consts::TAU / 60.0
            })
            .fold(0.0, f64::max);
        let power = move |v: f64| 0.9 * peak_power / (m * v.max(5.0));
        let drag_area = p.aero.drag_area;
        let drag = move |v: f64| 0.5 * AIR_DENSITY * drag_area * v * v / m + 0.015 * GRAVITY;
        let profile = line.speed_profile(&grip, power, drag);
        let r = def.rear_tire.mf.unloaded_radius.min(def.front_tire.mf.unloaded_radius);
        let brake_full = p.brakes.max_torque / (r * m);
        Self { line, profile, grip, inset, brake_full }
    }

    /// Flying-lap time the profile predicts [s].
    pub fn predicted_lap(&self) -> f64 {
        self.profile.lap_time(&self.line)
    }
}

/// Full-throttle torque, linear between curve points.
fn torque_at(curve: &[[f64; 2]], rpm: f64) -> f64 {
    for w in curve.windows(2) {
        if rpm <= w[1][0] {
            let a = ((rpm - w[0][0]) / (w[1][0] - w[0][0])).clamp(0.0, 1.0);
            return w[0][1] + a * (w[1][1] - w[0][1]);
        }
    }
    curve[curve.len() - 1][1]
}

/// Another car as a robot sees it.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Traffic {
    /// Along the lap [m] and across, left of the centreline [m].
    pub s: f64,
    pub offset: f64,
    /// Along the track [m/s].
    pub speed: f64,
}

impl Traffic {
    /// Every car in `states` on `track`, into `out`; `hints` (one per car,
    /// kept between calls) make each lookup local.
    pub fn locate_all(track: &Track, states: &[BodyState], hints: &mut Vec<Option<usize>>, out: &mut Vec<Traffic>) {
        hints.resize(states.len(), None);
        out.clear();
        for (st, hint) in states.iter().zip(hints.iter_mut()) {
            let loc = track.locate(st.position, *hint);
            *hint = Some(loc.index);
            let t = track.stations()[loc.index].tangent;
            out.push(Traffic { s: loc.s, offset: loc.offset, speed: st.velocity.x * t.x + st.velocity.y * t.y });
        }
    }
}

/// Bumper to bumper and across, with a little room [m] (the FF1600's
/// contact shape is 4.2 m long and 1.72 m wide over its wheels).
const CAR_LENGTH: f64 = 4.3;
const CAR_WIDTH: f64 = 1.75;
/// Following: the gap kept to the car ahead [m] and its growth with
/// speed [s]; the share of the plan's braking the safe distance allows
/// for; how fast it closes an excess over the safe speed [s].
const FOLLOW_GAP: f64 = 1.5;
const FOLLOW_TIME: f64 = 0.25;
const FOLLOW_BRAKING: f64 = 0.85;
const FOLLOW_CLOSE: f64 = 0.5;
/// A car alongside is kept this far beyond a car's width across [m].
const SIDE_ROOM: f64 = 0.5;
/// The line moves across with this time constant [s].
const SHIFT_TIME: f64 = 0.5;

/// Who a robot is behind the wheel (APE-34).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Driver {
    /// Its race number: the seed of everything random about it.
    pub number: u32,
    /// Its pace as a share of the field's (planned at that many g).
    pub pace: f64,
    /// How far its speed wanders from the plan, sector to sector and lap
    /// to lap (one standard deviation, a share).
    pub wander: f64,
    /// The time gap it follows at, over the default [-] (less: closer).
    pub gap: f64,
    /// The chance, per braking zone, that it brakes too late.
    pub mistakes: f64,
}

impl Default for Driver {
    /// The reference robot: the plan exactly, every lap.
    fn default() -> Self {
        Self { number: 0, pace: 1.0, wander: 0.0, gap: 1.0, mistakes: 0.0 }
    }
}

/// A number from `a`, `b`, `c` hashed, uniform in [0, 1).
fn hash01(a: u64, b: u64, c: u64) -> f64 {
    let mut x = a.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ b.wrapping_mul(0xC2B2_AE3D_27D4_EB4F) ^ c.wrapping_mul(0x1656_67B1_9E37_79F9);
    x ^= x >> 33;
    x = x.wrapping_mul(0xFF51_AFD7_ED55_8CCD);
    x ^= x >> 33;
    x = x.wrapping_mul(0xC4CE_B9FE_1A85_EC53);
    x ^= x >> 33;
    (x >> 11) as f64 / (1u64 << 53) as f64
}

impl Driver {
    /// Car `number`'s driver in a field: pace 96 to 100 % of the field's,
    /// wander 0.3 to 1.2 %, a follow gap 0.7 to 1.3 of the default, a
    /// mistake in 0.5 to 2 % of braking zones; each drawn from the number.
    pub fn of(number: u32) -> Self {
        let n = u64::from(number);
        let draw = |k: u64| hash01(n, 0x5EED, k);
        Self {
            number,
            pace: 0.96 + 0.04 * draw(1),
            wander: 0.003 + 0.009 * draw(2),
            gap: 0.7 + 0.6 * draw(3),
            mistakes: 0.005 + 0.015 * draw(4),
        }
    }

    /// A share of normal noise for (lap, sector), mean 0, sd 1 (the sum of
    /// four uniforms, scaled).
    fn noise(&self, lap: u64, sector: u64) -> f64 {
        let n = u64::from(self.number);
        let sum: f64 = (0..4).map(|k| hash01(n, lap * 4096 + sector, 100 + k)).sum();
        (sum - 2.0) * (3.0f64).sqrt()
    }

    /// Its speed over the plan's at `s` on lap `lap` [share]: the wander,
    /// smoothly from sector to sector (every [`WANDER_SECTOR`] m), and a
    /// late braking zone now and then (`braking`: the plan slows here).
    fn speed_factor(&self, s: f64, lap: u64, braking: bool) -> f64 {
        if self.wander == 0.0 && self.mistakes == 0.0 {
            return 1.0;
        }
        let u = s / WANDER_SECTOR;
        let (k, f) = (u.floor(), u - u.floor());
        let at = |k: f64| self.noise(lap, k as u64);
        let t = f * f * (3.0 - 2.0 * f);
        let mut factor = 1.0 + self.wander * (at(k) * (1.0 - t) + at(k + 1.0) * t);
        // A mistake: this braking zone (the sector it is in) taken late.
        if braking && hash01(u64::from(self.number), lap * 4096 + k as u64, 7) < self.mistakes {
            factor += MISTAKE;
        }
        factor
    }
}

/// The wander changes over this distance [m].
const WANDER_SECTOR: f64 = 150.0;
/// A late braking zone carries this much more speed [share].
const MISTAKE: f64 = 0.04;

#[derive(Debug, Clone, Default)]
pub struct Autopilot {
    hint: Option<usize>,
    /// Smoothed steering-wheel angle [rad].
    steer: f64,
    /// Lateral acceleration it plans corners for [m/s^2].
    pub corner_accel: f64,
    pub max_speed: f64,
    /// Follow a line this far left of the centreline [m] (negative: right).
    /// Centreline mode only.
    pub offset: f64,
    /// Racing-line mode: the line and speeds to follow.
    plan: Option<Arc<Plan>>,
    /// Racing-line mode: integrated lateral error [m].
    integral: f64,
    /// Racing-line mode: how far across from the line it drives now, to
    /// keep clear of a car alongside [m] (left positive).
    shift: f64,
    /// Who drives (APE-34; the reference robot by default).
    pub driver: Driver,
    /// Laps begun (for the driver's wander), and where it was on the lap.
    lap: u64,
    last_s: Option<f64>,
}

impl Autopilot {
    pub fn new() -> Self {
        Self { hint: None, steer: 0.0, corner_accel: 0.8 * GRAVITY, max_speed: 45.0, offset: 0.0, plan: None, integral: 0.0, shift: 0.0, driver: Driver::default(), lap: 0, last_s: None }
    }

    /// Default pace of the racing-line robot [g].
    pub const RACING_PACE: f64 = 1.1;

    /// A robot on a minimum-curvature racing line, cornering and braking
    /// at `pace_g` g.
    pub fn racing(track: &Track, def: &CarDefinition, pace_g: f64) -> Self {
        Self::with_plan(Arc::new(Plan::new(track, def, pace_g, RACING_MARGIN)))
    }

    /// A robot following a prepared plan.
    pub fn with_plan(plan: Arc<Plan>) -> Self {
        let corner_accel = plan.grip.lateral;
        Self { corner_accel, max_speed: plan.grip.top_speed, plan: Some(plan), ..Self::new() }
    }

    pub fn plan(&self) -> Option<&Arc<Plan>> {
        self.plan.as_ref()
    }

    /// Lateral distance of the car from the line this robot follows [m]
    /// (left positive), given where the car is on the track.
    pub fn line_error(&self, track: &Track, loc: apex_track::Location) -> f64 {
        match &self.plan {
            Some(plan) => loc.offset - interp(&plan.line.offsets, loc.s / (track.length() / track.stations().len() as f64)),
            None => loc.offset - self.offset,
        }
    }

    pub fn reset(&mut self) {
        self.hint = None;
        self.steer = 0.0;
        self.integral = 0.0;
        self.shift = 0.0;
    }

    /// Controls for the next step of length `dt` [s]. Starter and shifts
    /// go to the car through `inputs` (a plain `Car`, or a recording one).
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn controls(&mut self, track: &Track, inputs: &mut impl CarInputs, last: &CarOutput, dt: f64) -> Controls {
        self.controls_in_traffic(track, inputs, last, &[], usize::MAX, dt)
    }

    /// [`Self::controls`] among the cars of `traffic`, this one at `me`
    /// in it (the racing robot follows and keeps clear; the centreline
    /// robot ignores them).
    pub fn controls_in_traffic(&mut self, track: &Track, inputs: &mut impl CarInputs, last: &CarOutput, traffic: &[Traffic], me: usize, dt: f64) -> Controls {
        if let Some(plan) = self.plan.clone() {
            return self.racing_controls(&plan, track, inputs, last, traffic, me, dt);
        }
        let car = inputs.car();
        let speed = car.body_velocity().x.max(0.0);
        let loc = track.locate(car.position, self.hint);
        self.hint = Some(loc.index);
        let stations = track.stations();
        let n = stations.len();
        let ds = track.length() / n as f64;
        let ahead = |metres: f64| stations[(loc.index + (metres / ds).round() as usize) % n];

        // Steering: pure pursuit on a point ahead on the line, interpolated
        // between stations, low-passed like a human hand (~60 ms).
        let lookahead = 8.0 + 0.6 * speed;
        let s = loc.s + lookahead;
        let i = (s / ds).floor();
        let frac = s / ds - i;
        let (a, b) = (stations[i as usize % n], stations[(i as usize + 1) % n]);
        let target = a.centre + (b.centre - a.centre) * frac + (a.left + (b.left - a.left) * frac) * self.offset;
        let to = car.pose().inverse_transform_point(target);
        let alpha = to.y.atan2(to.x);
        let p = &car.definition().params;
        let road_wheel = (2.0 * p.geometry.wheelbase * alpha.sin() / lookahead).atan();
        self.steer += (road_wheel * p.steering.ratio - self.steer) * (1.0 - (-dt / 0.06).exp());
        let steering_wheel_angle = self.steer;

        // Speed: the slowest corner within braking distance sets the target.
        let decel = 0.8 * GRAVITY;
        let horizon = speed * speed / (2.0 * decel) + 30.0;
        let mut target_speed = self.max_speed;
        let mut d = 0.0;
        while d < horizon {
            let k = ahead(d).curvature.abs().max(1e-4);
            let corner = (self.corner_accel / k).sqrt();
            // Speed we may carry here and still slow to `corner` by distance d.
            target_speed = target_speed.min((corner * corner + 2.0 * decel * d).sqrt());
            d += 2.0;
        }
        let err = target_speed - speed;
        let throttle = (0.4 * err).clamp(0.0, 1.0);
        let brake = (-0.25 * err).clamp(0.0, 1.0);

        shift(inputs, last, throttle);
        Controls { steering_wheel_angle, throttle, brake, clutch: None }
    }

    /// Racing-line mode. Steering: the line's curvature a little ahead
    /// (feedforward, with the car's understeer gradient) plus feedback on
    /// the lateral (proportional and integral), heading and yaw-rate error,
    /// a damped path follower over a preview distance that grows with
    /// speed. Gains tuned on `drive lap`: tighter ones spin the car at the
    /// hairpin on cold tires. Pedals: the
    /// profile's speed a little ahead, with its deceleration fed forward
    /// to the brake.
    #[allow(clippy::too_many_arguments)]
    fn racing_controls(&mut self, plan: &Plan, track: &Track, inputs: &mut impl CarInputs, last: &CarOutput, traffic: &[Traffic], me: usize, dt: f64) -> Controls {
        let car = inputs.car();
        let speed = car.body_velocity().x.max(0.0);
        let loc = track.locate(car.position, self.hint);
        self.hint = Some(loc.index);
        let n = track.stations().len();
        let ds = track.length() / n as f64;
        let u = loc.s / ds;
        let line = &plan.line;
        let (limit, decel) = self.traffic(plan, track, loc, speed, traffic, me, dt);
        if self.last_s.is_some_and(|l| loc.s < l - 0.5 * track.length()) {
            self.lap += 1;
        }
        self.last_s = Some(loc.s);

        // Errors against the line (moved across for traffic) at the car's
        // station: lateral (car left of the line positive) and heading of
        // the velocity against the line (left positive).
        let e = loc.offset - (interp(&line.offsets, u) + self.shift);
        let t = line.tangents[(u.round() as usize) % n];
        let course = if speed > 3.0 {
            Vec3::new(car.velocity.x, car.velocity.y, 0.0)
        } else {
            car.pose().transform_vector(Vec3::new(1.0, 0.0, 0.0))
        };
        let heading = (t.x * course.y - t.y * course.x).atan2(t.x * course.x + t.y * course.y);

        let p = &car.definition().params;
        // Curvature from a little ahead: the hand's low-pass and the tires'
        // relaxation make the car answer late.
        let k_ff = interp(&line.curvature, u + LEAD * speed / ds);
        let preview = PREVIEW_BASE + PREVIEW_TIME * speed;
        // Integral of the lateral error over distance, as metres of
        // standing error (understeer the feedforward misses, banking);
        // clamped, and only while moving.
        self.integral = (self.integral + e * speed * dt / INTEGRAL_DISTANCE).clamp(-1.5, 1.5);
        let e = e + self.integral;
        // Yaw-rate damping: a car rotating faster than the line asks for
        // (oversteer) gets less lock, or opposite lock, at once, before the
        // course has swung round.
        let yaw_excess = (car.angular_velocity.z - speed * k_ff) / speed.max(5.0);
        let k_cmd = k_ff - e / (preview * preview) - HEADING_GAIN * heading / preview - YAW_DAMPING * yaw_excess;
        // Understeer gradient ~0.36 deg/g at the road wheels (chassis-rig).
        const UNDERSTEER: f64 = 0.36 * std::f64::consts::PI / 180.0 / GRAVITY;
        let road_wheel = (p.geometry.wheelbase * k_cmd).atan() + UNDERSTEER * speed * speed * k_cmd;
        self.steer += (road_wheel * p.steering.ratio - self.steer) * (1.0 - (-dt / HAND).exp());
        let steering_wheel_angle = self.steer;

        // Pedals: the profile, under the speed the car ahead allows.
        let ahead = u + PEDAL_LEAD * speed / ds;
        let a_plan = interp(&plan.profile.accel, ahead);
        let factor = self.driver.speed_factor(loc.s, self.lap, a_plan < -0.5);
        let target = (interp(&plan.profile.speed, ahead) * factor).min(limit);
        let a_ff = a_plan.min(-decel);
        let err = target - speed;
        // A braking zone brakes, unless the car is far below the speed it
        // plans there: standing on a grid slot inside one, it must drive.
        let braking = (a_ff < -0.5 && err < SLOW_IN_BRAKING) || err < -1.0;
        let (mut throttle, mut brake) = if braking {
            let ff = (-a_ff).max(0.0) / plan.brake_full;
            (0.0, (ff + 0.15 * (-err)).clamp(0.0, 1.0))
        } else {
            ((0.6 * err + 0.3).clamp(0.0, 1.0), 0.0)
        };
        // The robot's own feet, from last step's tires: ease the brake when
        // a wheel starts to lock, and both pedals when the rear slides more
        // than the front (it is stepping out).
        let c = &last.corners;
        let lock = c.iter().map(|c| c.wheel.slip_ratio).fold(0.0, f64::min);
        if lock < -0.12 {
            brake *= 0.6;
        }
        let front = 0.5 * (c[0].wheel.slip_angle.abs() + c[1].wheel.slip_angle.abs());
        let rear = 0.5 * (c[2].wheel.slip_angle.abs() + c[3].wheel.slip_angle.abs());
        if rear > front + 0.02 && speed > 5.0 {
            brake *= 0.5;
            throttle *= 0.5;
        }
        shift(inputs, last, throttle);
        Controls { steering_wheel_angle, throttle, brake, clutch: None }
    }
}

impl Autopilot {
    /// What the cars round it ask of the robot at `loc`, going `speed`:
    /// the speed it may carry (the car ahead in its path) and the
    /// deceleration it needs for that car [m/s^2]; and it moves its line
    /// across for a car alongside.
    #[allow(clippy::too_many_arguments)]
    fn traffic(&mut self, plan: &Plan, track: &Track, loc: apex_track::Location, speed: f64, traffic: &[Traffic], me: usize, dt: f64) -> (f64, f64) {
        let (mut limit, mut decel) = (f64::INFINITY, 0.0f64);
        let len = track.length();
        let stations = track.stations();
        let n = stations.len();
        let ds = len / n as f64;
        let line_at = |s: f64| interp(&plan.line.offsets, s / ds);
        let horizon = 40.0 + 3.0 * speed;
        // Where across it wants to be for cars alongside (None: the line).
        let mut wanted: Option<f64> = None;
        for (j, t) in traffic.iter().enumerate() {
            if j == me {
                continue;
            }
            let gap_s = (t.s - loc.s + 0.5 * len).rem_euclid(len) - 0.5 * len;
            // Ahead, in the path it means to take where that car is.
            let across = t.offset - (line_at(t.s) + self.shift);
            if gap_s > 0.0 && gap_s < horizon && across.abs() < CAR_WIDTH + 0.3 {
                let gap = gap_s - CAR_LENGTH;
                let keep = FOLLOW_GAP + FOLLOW_TIME * self.driver.gap * speed;
                let theirs = t.speed.max(0.0);
                let room = gap - keep;
                let braking = FOLLOW_BRAKING * plan.grip.braking;
                let lim = if room > 0.0 { (theirs * theirs + 2.0 * braking * room).sqrt() } else { (theirs + 0.8 * room).max(0.0) };
                limit = limit.min(lim);
                if speed > lim {
                    decel = decel.max(((speed - lim) / FOLLOW_CLOSE).min(braking));
                }
            }
            // Alongside: keep a car's width and some room across.
            if gap_s.abs() < CAR_LENGTH + 1.0 {
                let side = t.offset - loc.offset;
                if side.abs() < CAR_WIDTH + SIDE_ROOM {
                    let away = if side >= 0.0 { -1.0 } else { 1.0 };
                    let want = t.offset + away * (CAR_WIDTH + SIDE_ROOM) - line_at(loc.s);
                    wanted = Some(match wanted {
                        Some(w) if w.abs() > want.abs() => w,
                        _ => want,
                    });
                }
            }
        }
        // Within the track: as far across as the line itself keeps inside.
        let half = stations[loc.index].half_width - plan.inset;
        let here = line_at(loc.s);
        let target = wanted.map_or(0.0, |w| (here + w).clamp(-half, half) - here);
        self.shift += (target - self.shift) * (1.0 - (-dt / SHIFT_TIME).exp());
        (limit, decel)
    }
}

/// Racing mode: the planned line keeps the outer tires' centres this far
/// inside the track edge [m]; tracking error (up to ~0.6 m) eats into it.
const RACING_MARGIN: f64 = 0.45;
/// Racing mode: preview distance for the path feedback, base [m] and
/// growth with speed [s].
const PREVIEW_BASE: f64 = 4.0;
const PREVIEW_TIME: f64 = 0.25;
/// Racing mode: distance over which the integral removes a standing error [m].
const INTEGRAL_DISTANCE: f64 = 60.0;
/// Racing mode: heading-error gain over the preview distance [-].
const HEADING_GAIN: f64 = 2.2;
/// Racing mode: yaw-rate feedback gain [-].
const YAW_DAMPING: f64 = 1.0;
/// Racing mode: steering feedforward looks this far ahead [s].
const LEAD: f64 = 0.12;
/// Racing mode: the hand's low-pass time constant [s].
const HAND: f64 = 0.03;
/// Racing mode: pedals look this far ahead on the profile [s].
const PEDAL_LEAD: f64 = 0.15;
/// Racing mode: in a braking zone, a car this much slower than the profile
/// [m/s] accelerates instead (off the grid, after a spin).
const SLOW_IN_BRAKING: f64 = 5.0;

/// Starter when stalled; shifts by rpm.
fn shift(inputs: &mut impl CarInputs, last: &CarOutput, throttle: f64) {
    let dt = &last.drivetrain;
    // A stalled robot presses the starter (whether or not auto-start is on).
    inputs.set_starter(dt.stalled);
    if dt.gear > 0 && dt.rpm > 6300.0 && throttle > 0.5 {
        inputs.shift_up();
    } else if dt.gear > 1 && dt.rpm < 3000.0 {
        inputs.shift_down();
    }
}

/// Linear interpolation in a closed per-station sequence at fractional
/// station `u`.
fn interp(v: &[f64], u: f64) -> f64 {
    let n = v.len();
    let u = u.rem_euclid(n as f64);
    let i = u.floor();
    let f = u - i;
    let i = i as usize % n;
    v[i] * (1.0 - f) + v[(i + 1) % n] * f
}

#[cfg(test)]
mod driver_tests {
    use super::*;

    /// Drivers come from their numbers: the same every time, different
    /// from each other, inside their ranges.
    #[test]
    fn drivers_are_their_numbers() {
        assert_eq!(Driver::of(7), Driver::of(7));
        let all: Vec<Driver> = (1..=24).map(Driver::of).collect();
        for d in &all {
            assert!((0.96..=1.0).contains(&d.pace) && (0.003..=0.012).contains(&d.wander));
            assert!((0.7..=1.3).contains(&d.gap) && (0.005..=0.02).contains(&d.mistakes));
        }
        let paces: Vec<f64> = all.iter().map(|d| d.pace).collect();
        let spread = paces.iter().cloned().fold(0.0, f64::max) - paces.iter().cloned().fold(1.0, f64::min);
        assert!(spread > 0.025, "pace spread {spread}");
    }

    /// The wander averages out to the plan, as wide as the driver's, and
    /// the same lap again is the same; mistakes come at the driver's rate,
    /// only in braking zones.
    #[test]
    fn the_wander_and_the_mistakes_are_as_set() {
        let d = Driver { mistakes: 0.0, ..Driver::of(3) };
        let xs: Vec<f64> = (0..2000).flat_map(|lap| (0..12).map(move |k| (lap, k))).map(|(lap, k)| d.speed_factor(k as f64 * WANDER_SECTOR, lap, false) - 1.0).collect();
        let mean = xs.iter().sum::<f64>() / xs.len() as f64;
        let sd = (xs.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / xs.len() as f64).sqrt();
        assert!(mean.abs() < 0.1 * d.wander, "mean {mean}");
        assert!((sd / d.wander - 1.0).abs() < 0.1, "sd {sd} for {}", d.wander);
        assert_eq!(d.speed_factor(400.0, 5, true), d.speed_factor(400.0, 5, true));
        let m = Driver { wander: 0.0, ..Driver::of(3) };
        let late = (0..20_000).filter(|&lap| m.speed_factor(75.0, lap, true) > 1.0).count() as f64 / 20_000.0;
        assert!((late / m.mistakes - 1.0).abs() < 0.2, "{late} vs {}", m.mistakes);
        assert!((0..2000).all(|lap| m.speed_factor(75.0, lap, false) == 1.0));
        assert_eq!(Driver::default().speed_factor(123.0, 4, true), 1.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_track::LapTimer;
    use apex_vehicle::Car;
    use apex_vehicle::CarDefinition;
    use std::path::Path;
    use std::sync::Arc;

    /// The robot laps the bundled track: the car, surface queries, kerbs,
    /// elevation and banking all work together without leaving the road.
    #[test]
    fn robot_laps_the_bundled_track() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/apex_park.toml").expect("track"));
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
        let mut car = Car::new(def);
        car.set_surface(track.clone());
        let (x, y, yaw) = track.start_position();
        car.place(x, y, yaw);

        let mut pilot = Autopilot::new();
        let mut timer = LapTimer::new();
        let mut out = CarOutput::default();
        let dt = 1e-3;
        let mut t = 0.0;
        let mut worst: f64 = 0.0;
        let mut hint = None;
        while timer.laps.is_empty() && t < 200.0 {
            let c = pilot.controls(&track, &mut car, &out, dt);
            out = car.step(&c, dt);
            t += dt;
            let loc = track.locate(car.position, hint);
            hint = Some(loc.index);
            worst = worst.max(loc.offset.abs());
            timer.update(&track, car.position, None, t);
        }
        let lap = timer.laps.first().expect("completed a lap").time;
        // ~1.9 km at a cautious 0.8 g: between 60 and 85 s.
        assert!((60.0..85.0).contains(&lap), "lap {lap:.2} s");
        assert!(worst < 3.0, "strayed {worst:.1} m from the centreline");
    }
}

#[cfg(test)]
mod kerb_tests {
    use super::*;
    use apex_track::LapTimer;
    use apex_vehicle::Car;
    use apex_vehicle::CarDefinition;
    use std::path::Path;
    use std::sync::Arc;

    /// Peaks over a lap following a line `offset` m left of the centreline.
    #[derive(Debug)]
    struct Peaks {
        /// Front-left load [N].
        load: f64,
        /// Front-left load averaged over 60 ms [N]: what is left once the
        /// wheel-hop (19 Hz) and kerb-ridge (30-60 Hz) ripple is smoothed out.
        slow_load: f64,
        /// Column torque magnitude [N m].
        torque: f64,
        /// Time the front-left tire spent on kerb [s].
        kerb_time: f64,
        /// Column torque rumble while the front left is on a kerb: rms of
        /// its change per 1 ms step [N m].
        kerb_rumble: f64,
        /// Column torque above ~10 Hz while on a kerb: rms of the torque
        /// less its 20 ms moving average [N m].
        kerb_ripple: f64,
        /// Front-left load ripple while on a kerb: rms of the load less its
        /// 20 ms moving average [N].
        kerb_load_ripple: f64,
    }

    fn lap_peaks(offset: f64, enveloping: bool) -> Peaks {
        const WINDOW: usize = 60; // steps of 1 ms
        const SHORT: usize = 20;
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/apex_park.toml").expect("track"));
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
        let p = def.params.clone();
        let mut car = Car::new(def);
        car.set_surface(track.clone());
        car.set_tire_enveloping(enveloping);
        let (x, y, yaw) = track.start_position();
        car.place(x, y, yaw);
        let mut pilot = Autopilot::new();
        pilot.offset = offset;
        pilot.corner_accel = 0.5 * GRAVITY;
        let mut out = CarOutput::default();
        let mut timer = LapTimer::new();
        let mut peaks = Peaks { load: 0.0, slow_load: 0.0, torque: 0.0, kerb_time: 0.0, kerb_rumble: 0.0, kerb_ripple: 0.0, kerb_load_ripple: 0.0 };
        let (mut recent, mut sum) = ([0.0; WINDOW], 0.0);
        let (mut torques, mut loads) = ([0.0; SHORT], [0.0; SHORT]);
        let (mut torque_sum, mut load_sum) = (0.0, 0.0);
        let (mut rumble, mut ripple, mut load_ripple, mut on_kerb) = (0.0, 0.0, 0.0, 0usize);
        let mut prev_torque = 0.0;
        // Front-left contact patch in body coordinates (design ride height).
        let fl = apex_core::math::Vec3::new(
            p.geometry.wheelbase * (1.0 - p.mass.weight_front),
            0.5 * p.geometry.track_front,
            -p.mass.cg_height,
        );
        let mut step = 0;
        let mut t = 0.0;
        while timer.laps.is_empty() && t < 300.0 {
            let c = pilot.controls(&track, &mut car, &out, 1e-3);
            out = car.step(&c, 1e-3);
            t += 1e-3;
            timer.update(&track, car.position, None, t);
            let fz = out.corners[0].fz;
            sum += fz - recent[step % WINDOW];
            recent[step % WINDOW] = fz;
            let torque = out.steering_torque;
            torque_sum += torque - torques[step % SHORT];
            torques[step % SHORT] = torque;
            load_sum += fz - loads[step % SHORT];
            loads[step % SHORT] = fz;
            step += 1;
            if t > 1.0 {
                peaks.load = peaks.load.max(fz);
                peaks.slow_load = peaks.slow_load.max(sum / WINDOW as f64);
                peaks.torque = peaks.torque.max(torque.abs());
                let patch = car.pose().transform_point(fl);
                if track.material_at(patch) == apex_track::Material::Kerb {
                    on_kerb += 1;
                    rumble += (torque - prev_torque).powi(2);
                    // Centred 20 ms average, 10 ms late: compare with the
                    // sample 10 steps back.
                    let (late_torque, late_load) = (torques[(step + SHORT / 2) % SHORT], loads[(step + SHORT / 2) % SHORT]);
                    ripple += (late_torque - torque_sum / SHORT as f64).powi(2);
                    load_ripple += (late_load - load_sum / SHORT as f64).powi(2);
                }
            }
            prev_torque = torque;
        }
        assert!(!timer.laps.is_empty(), "no lap at offset {offset}");
        let n = on_kerb.max(1) as f64;
        peaks.kerb_time = on_kerb as f64 * 1e-3;
        peaks.kerb_rumble = (rumble / n).sqrt();
        peaks.kerb_ripple = (ripple / n).sqrt();
        peaks.kerb_load_ripple = (load_ripple / n).sqrt();
        peaks
    }

    /// Riding the left kerbs (and the grass edge where there are none) is
    /// felt, but kerb ends and edges are ramps, not walls: point contact
    /// would turn a square step into a load spike and a kick in the wheel.
    /// The ends and edges are judged on the slow load. The ridges ripple it
    /// on top, much as on a real car: the unsprung mass (hop at ~19 Hz)
    /// cannot follow 30-60 Hz ridges, so the tire takes them, and the wheel
    /// skips from ridge to ridge at speed.
    #[test]
    fn kerbs_are_felt_but_do_not_spike() {
        let centre = lap_peaks(0.0, true);
        let kerb = lap_peaks(4.6, true);
        assert!(kerb.load > 1.1 * centre.load, "kerbs not felt: {kerb:?} vs {centre:?}");
        assert!(kerb.slow_load < 1.8 * centre.slow_load, "kerb load spike: {kerb:?} vs {centre:?}");
        assert!(kerb.load < 2.2 * centre.load, "kerb ridge ripple too big: {kerb:?} vs {centre:?}");
        assert!(kerb.torque < 1.4 * centre.torque, "kerb torque spike: {kerb:?} vs {centre:?}");
    }

    /// The same laps with point contact and with enveloping tires. The kerb
    /// ridges (0.5 m) and the kerb and verge ramps are longer than the
    /// ~8 cm contact patch, so enveloping only takes the edge off the
    /// ridges (~7 %); off the kerbs the track has nothing short enough for
    /// it to change.
    #[test]
    fn enveloping_on_kerbs() {
        let (point, cams) = (lap_peaks(4.6, false), lap_peaks(4.6, true));
        let (point_c, cams_c) = (lap_peaks(0.0, false), lap_peaks(0.0, true));
        println!("centre line, point contact: {point_c:?}");
        println!("centre line, enveloping:    {cams_c:?}");
        println!("kerb line,   point contact: {point:?}");
        println!("kerb line,   enveloping:    {cams:?}");
        let near = |a: f64, b: f64, tol: f64| (a / b - 1.0).abs() < tol;
        assert!(near(cams_c.load, point_c.load, 0.01) && near(cams_c.torque, point_c.torque, 0.01), "centre line changed");
        assert!(cams.kerb_time > 10.0, "kerb lap spent {:.1} s on kerbs", cams.kerb_time);
        for (what, c, p) in [
            ("rumble", cams.kerb_rumble, point.kerb_rumble),
            ("torque ripple", cams.kerb_ripple, point.kerb_ripple),
            ("load ripple", cams.kerb_load_ripple, point.kerb_load_ripple),
        ] {
            assert!(c < 0.97 * p && c > 0.8 * p, "kerb {what}: {c:.3} enveloping vs {p:.3} point contact");
        }
        assert!(cams.load <= point.load, "kerb peak load {:.0} vs {:.0}", cams.load, point.load);
    }
}

#[cfg(test)]
mod limit_tests {
    use super::*;
    use apex_track::LapTimer;
    use apex_vehicle::CarDefinition;
    use apex_vehicle::Car;
    use apex_vehicle::car::FL;
    use std::path::Path;
    use std::sync::Arc;

    /// A lap near the grip limit (1.1 g planned) is smooth in the wheel and
    /// keeps the lightly loaded inside front on the road. Faceted track
    /// normals used to make it rumble here and bounce that wheel off the
    /// ground ~20 times a lap (seen on hardware).
    ///
    /// Isothermal tires: this robot at 1.1 g is marginal (the car is
    /// already sliding at 1.3 g into the corner at s ~1340 m), and grip
    /// within 0.6 % of the isothermal value is enough to tip it into a spin
    /// there; that is the robot, not the track surface this test is about.
    #[test]
    fn near_limit_lap_is_smooth() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/apex_park.toml").expect("track"));
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
        let mut car = Car::new(def);
        car.set_thermal_grip(false);
        car.set_surface(track.clone());
        let (x, y, yaw) = track.start_position();
        car.place(x, y, yaw);
        let mut pilot = Autopilot::new();
        pilot.corner_accel = 1.1 * GRAVITY;
        pilot.max_speed = 60.0;
        let mut out = CarOutput::default();
        let mut timer = LapTimer::new();
        let (mut prev_torque, mut prev_fz) = (0.0, 0.0);
        let (mut sum, mut count, mut lift_offs) = (0.0, 0.0, 0);
        let mut t = 0.0;
        while timer.laps.is_empty() && t < 300.0 {
            let c = pilot.controls(&track, &mut car, &out, 1e-3);
            out = car.step(&c, 1e-3);
            t += 1e-3;
            timer.update(&track, car.position, None, t);
            let fz = out.corners[FL].fz;
            if t > 1.0 {
                sum += (out.steering_torque - prev_torque).powi(2);
                count += 1.0;
                if fz == 0.0 && prev_fz > 0.0 {
                    lift_offs += 1;
                }
            }
            prev_torque = out.steering_torque;
            prev_fz = fz;
        }
        assert!(!timer.laps.is_empty(), "no lap");
        let rms = (sum / count).sqrt();
        println!("near-limit lap {:.3} s, rumble {rms:.4} N m per step, {lift_offs} lift-offs", timer.laps[0].time);
        assert!(rms < 0.03, "column torque changes {rms:.3} N m per step (rumble)");
        assert_eq!(lift_offs, 0, "inside front bounced off the road");
    }
}

#[cfg(test)]
mod racing_tests {
    use super::*;
    use crate::laps::wheel_contacts;
    use apex_track::LapTimer;
    use apex_vehicle::Car;
    use std::path::Path;

    fn venue() -> (Arc<Track>, CarDefinition) {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/apex_park.toml").expect("track"));
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
        (track, def)
    }

    /// The plan: the line stays inside the band that keeps the outer tires
    /// `RACING_MARGIN` inside the edge, and on the same grip it predicts a
    /// much faster lap than the same speed planning on the centreline.
    #[test]
    fn plan_is_inside_the_track_and_faster_than_the_centreline() {
        let (track, def) = venue();
        let plan = Plan::new(&track, &def, Autopilot::RACING_PACE, RACING_MARGIN);
        let centre = Plan::centreline(&track, &def, Autopilot::RACING_PACE);
        let half_car = 0.5 * def.params.geometry.track_front.max(def.params.geometry.track_rear);
        assert!((plan.inset - (half_car + RACING_MARGIN)).abs() < 1e-12);
        for (st, o) in track.stations().iter().zip(&plan.line.offsets) {
            assert!(o.abs() <= st.half_width - plan.inset + 1e-12, "line {o:.3} m out at s = {:.0} m, band {:.3}", st.s, st.half_width - plan.inset);
        }
        let (t, tc) = (plan.predicted_lap(), centre.predicted_lap());
        println!("predicted at {} g: racing line {t:.3} s, centreline {tc:.3} s", Autopilot::RACING_PACE);
        assert!(t < tc - 4.0, "racing line {t:.2} s vs centreline {tc:.2} s");
        // The profile never asks for more than the planned lateral grip,
        // given the load from the hills and the banking (Apex Park's banked
        // sweeper and hairpin: a little more than on the flat).
        let l = &plan.line;
        for (i, v) in plan.profile.speed.iter().enumerate() {
            let load = (1.0 + v * v * l.vertical_curvature[i] / GRAVITY).max(0.05);
            let bank = GRAVITY * (-l.bank[i] * l.curvature[i].signum()).sin();
            assert!(v * v * l.curvature[i].abs() <= (plan.grip.lateral * load + bank) * (1.0 + 1e-6) + 1e-9, "station {i}");
        }
    }

    struct LapRun {
        laps: Vec<apex_track::Lap>,
        /// Furthest any tire got past the edge (negative: all stayed on) [m].
        outermost: f64,
        /// Furthest from the robot's own line after lap 1 [m].
        line_error: f64,
    }

    fn run(mut pilot: Autopilot, laps: usize) -> LapRun {
        let (track, def) = venue();
        let mut car = Car::new(def);
        car.set_surface(track.clone());
        let (x, y, yaw) = track.start_position();
        car.place(x, y, yaw);
        let mut timer = LapTimer::new();
        let mut out = CarOutput::default();
        let (dt, mut t) = (1e-3, 0.0);
        let (mut outermost, mut line_error) = (f64::NEG_INFINITY, 0.0f64);
        let mut hint = None;
        while timer.laps.len() < laps && t < 100.0 * laps as f64 {
            let c = pilot.controls(&track, &mut car, &out, dt);
            out = car.step(&c, dt);
            t += dt;
            timer.update(&track, car.position, Some(&wheel_contacts(&car, &out)), t);
            if timer.in_progress().is_some() {
                outermost = timer.limits().beyond.iter().copied().fold(outermost, f64::max);
            }
            let loc = track.locate(car.position, hint);
            hint = Some(loc.index);
            if !timer.laps.is_empty() {
                line_error = line_error.max(pilot.line_error(&track, loc).abs());
            }
        }
        LapRun { laps: timer.laps, outermost, line_error }
    }

    /// The racing-line robot laps Apex Park much faster than the centreline
    /// robot, with every tire on the track the whole time, close to its
    /// line; lap 2 is a flying lap on warmer tires.
    #[test]
    fn racing_robot_is_faster_and_keeps_all_tires_on_track() {
        let (track, def) = venue();
        let new = run(Autopilot::racing(&track, &def, Autopilot::RACING_PACE), 2);
        let old = run(Autopilot::new(), 1);
        let times: Vec<f64> = new.laps.iter().map(|l| l.time).collect();
        println!(
            "racing line: laps {times:.3?} s, outermost tire {:.3} m past the edge, line error {:.3} m; centreline robot lap 1 {:.3} s",
            new.outermost, new.line_error, old.laps[0].time
        );
        assert_eq!(new.laps.len(), 2, "racing robot did not finish two laps");
        for lap in &new.laps {
            assert!(lap.valid() && lap.excursions == 0, "{lap:?}");
        }
        assert!(new.outermost < 0.0, "a tire went {:.3} m past the edge", new.outermost);
        assert!(new.line_error < 1.0, "{:.2} m off the line", new.line_error);
        // Measured: 59.83 / 58.42 s against the centreline robot's 71.41 s.
        assert!(new.laps[0].time < old.laps[0].time - 8.0, "{times:?} vs {}", old.laps[0].time);
        assert!(new.laps[1].time < 60.0 && new.laps[1].time < new.laps[0].time, "{times:?}");
    }

    /// `line_error` is measured against the line the robot follows: the
    /// centreline robot's own offset, the racing robot's line.
    #[test]
    fn line_error_is_against_the_robots_own_line() {
        let (track, def) = venue();
        let st = track.stations()[100];
        let loc = apex_track::Location { s: st.s, offset: 1.0, index: 100 };
        let mut centre = Autopilot::new();
        centre.offset = 0.25;
        assert!((centre.line_error(&track, loc) - 0.75).abs() < 1e-12);
        let racing = Autopilot::racing(&track, &def, 1.0);
        let off = racing.plan().unwrap().line.offsets[100];
        assert!((racing.line_error(&track, loc) - (1.0 - off)).abs() < 1e-9);
    }
}
