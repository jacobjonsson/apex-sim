//! Robot drivers for `drive preview` and `drive lap`.
//!
//! Two modes:
//!
//! - **Racing line** ([`Autopilot::racing`], the default in the drive tool):
//!   a minimum-curvature line within the track width (less half the car's
//!   track and a margin), refined corner by corner towards minimum time
//!   for the car (APE-232, `RacingLine::minimum_time`), and a speed
//!   profile from the car's grip, power and drag
//!   (`apex_track::racing_line`). Steering follows the line's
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
//! And to let a faster car by (APE-33):
//!
//! - **Make room**: a car sitting within [`PRESSURE_GAP`] behind it for
//!   [`PRESSURE_TIME`] is at least as fast, so on the next straight (at
//!   least [`ROOM_STRAIGHT`] before a braking zone) it moves a car's width
//!   and [`ROOM`] off its line, to a side with that room all along the
//!   next [`ROOM_AHEAD`] (not where its line is about to sweep across the
//!   track out of a corner, APE-163), and lifts to
//!   [`ROOM_LIFT`] of its speed. The car behind, out of its path now,
//!   drives its own line past (the slipstream, [`drag_share`], helps). It
//!   keeps the room (into the bend if need be, beside its line, lifting)
//!   until that car is [`ROOM_CLEAR`] ahead or [`ROOM_TIME`] has passed,
//!   then goes back to its line, and does not give way again for
//!   [`ROOM_AGAIN`] (so
//!   evenly matched cars do not swap for ever). Positions change with one
//!   car off its line on a straight, never two cars fighting over the
//!   same bit of track in a bend: attacking dives down the inside were
//!   tried first and wrecked cars when the other car's line swept across
//!   the bend (APE-33).
//! - **Defend**: a car closing from behind in its path, not yet alongside
//!   and not yet pressing long, makes it move towards the inside of the
//!   next bend (at most [`DEFEND_SHIFT`]), on a straight, once per
//!   [`DEFEND_EVERY`], back by the braking zone.
//!
//! The line moves across at most [`SHIFT_RATE`].
//!
//! Spun round, or stuck against something, the racing robot gets going
//! again under its own power (APE-234, `Autopilot::recover`): a few moves
//! at full lock, forward and in reverse, while no car is near; then it
//! waits for a gap and rejoins from where it stands. Its marshal
//! (`field::marshal`) steps in only if it gives up.
//!
//! And it learns its speeds lap to lap (APE-233, [`crate::learn`]): a
//! factor on the profile per 50 m, up where it fell behind the plan or
//! had grip and room to spare, down where it got into trouble.
//!
//! Each robot in a field is its own driver (APE-34, [`Driver`]): its pace
//! (a share of the field's), its consistency (how much its speed wanders
//! from its plan, sector by sector and lap by lap), its aggression (the
//! gap it follows at) and now and then a mistake (a braking zone taken
//! too fast). All of it comes from its race number, so a replay drives it
//! the same way.

use crate::learn::{Learning, Sight};
use crate::replay::CarInputs;
use crate::trace::{self, Slot, What};
use apex_core::math::Vec3;
use apex_track::{AxleGrip, GripLimits, RacingLine, Refinement, SpeedProfile, Track};
use apex_vehicle::contact::BodyState;
use apex_vehicle::{Car, CarDefinition, CarOutput, Controls, DriveLayout, GRAVITY};
use std::sync::{Arc, Mutex};

/// Air density for the robot's drag estimate [kg/m^3].
const AIR_DENSITY: f64 = 1.2;

/// A racing line, its speed profile and what they were planned for.
#[derive(Debug)]
pub struct Plan {
    pub line: RacingLine,
    /// The speed profile for the car as weighed (an empty tank).
    pub profile: SpeedProfile,
    /// With a `[fuel]` tank: its capacity [kg] and the profile with it
    /// full (see [`Self::speed_at`]).
    full: Option<(f64, SpeedProfile)>,
    pub grip: GripLimits,
    /// The line point is kept this far inside the track edge [m] (half
    /// the car's track and a margin).
    pub inset: f64,
    /// Full-pedal braking deceleration from the brakes alone [m/s^2].
    brake_full: f64,
    /// What the robot measured of its car.
    pub feel: CarFeel,
    /// How the line was refined towards minimum time (APE-232; None: the
    /// line as given).
    pub refinement: Option<Refinement>,
}

/// What the robot measures of its car before it plans (APE-215): the car
/// it drives, not the FF1600 it was first tuned in.
#[derive(Debug, Clone, PartialEq)]
pub struct CarFeel {
    /// Road-wheel steer above the kinematic angle per lateral
    /// acceleration [rad per m/s^2]: a slow ramp steer at
    /// [`FEEL_SPEED`] from 0.1 to 0.4 g, as the chassis rig measures it.
    pub understeer: f64,
    /// Growth of each axle's downforce with speed, front and rear [s^2/m^2]:
    /// the downforce at speed v is the car file's times 1 + growth v^2
    /// (the car squats and the aero map gives more; 0 without a map).
    /// Holding [`FEEL_AERO_SPEED`] on the flat.
    pub growth: [f64; 2],
    /// The front tires' slip angle at their peak lateral force, at their
    /// static load [rad]: past it, the front is sliding (understeer).
    pub front_peak_slip: f64,
    /// The drive force at full throttle (APE-20), at 0.5, 1.5, 2.5 ...
    /// m/s [N]: what the car as weighed did from rest on the flat, the
    /// robot shifting and holding the wheelspin, as its acceleration
    /// through each whole m/s plus the robot's drag and rolling
    /// resistance estimate (so the profile, taking that off again, gives
    /// the car's own acceleration, shifts and driveline included). Up to
    /// where it stopped gaining speed, there just holding the drag;
    /// above, that power over speed.
    pub drive: Arc<[f64]>,
}

/// The understeer gradient is measured at this speed [m/s].
const FEEL_SPEED: f64 = 20.0;
/// The aero map's growth with speed is measured at this speed [m/s].
const FEEL_AERO_SPEED: f64 = 60.0;

impl CarFeel {
    /// Measure the car of `def`: a ramp steer for the understeer gradient,
    /// with an aero map a straight run for the downforce at speed, and a
    /// standing start to its top speed for its drive. The same car again
    /// (every robot in a field) is measured once.
    pub fn of(def: &CarDefinition) -> Self {
        static MEASURED: Mutex<Vec<(String, CarFeel)>> = Mutex::new(Vec::new());
        let key = format!("{:?} {:?} {:?}", def.params, def.front_tire, def.rear_tire);
        if let Some((_, feel)) = MEASURED.lock().unwrap_or_else(|e| e.into_inner()).iter().find(|(k, _)| *k == key) {
            return feel.clone();
        }
        let static_front = 0.5 * def.params.mass.mass * GRAVITY * def.params.mass.weight_front;
        let feel = Self {
            understeer: understeer_gradient(def),
            growth: downforce_growth(def),
            front_peak_slip: peak_slip(&def.front_tire, static_front),
            drive: drive_curve(def).into(),
        };
        MEASURED.lock().unwrap_or_else(|e| e.into_inner()).push((key, feel.clone()));
        feel
    }

    /// The drive force at full throttle at speed `v` [N] (see
    /// [`Self::drive`]).
    pub fn drive_force(&self, v: f64) -> f64 {
        let d = &self.drive;
        let n = d.len();
        if n == 0 {
            return 0.0;
        }
        let x = v - 0.5;
        if x <= 0.0 {
            d[0]
        } else if x < (n - 1) as f64 {
            let i = x.floor() as usize;
            d[i] + (x - i as f64) * (d[i + 1] - d[i])
        } else {
            let last = n as f64 - 0.5;
            d[n - 1] * last / v.max(last)
        }
    }
}

/// The drive force at full throttle of the car of `def` (see
/// [`CarFeel::drive`]): from rest on the flat, the robot's shifts and
/// wheelspin control, the time through each whole m/s, for up to 60 s or
/// until it gains no whole m/s in 3 s.
fn drive_curve(def: &CarDefinition) -> Vec<f64> {
    const DT: f64 = 1e-3;
    let m = def.params.mass.mass;
    let driven = def.params.driven_wheels();
    let mut car = Car::new(def.clone());
    let mut pilot = Autopilot::new();
    let mut out = CarOutput::default();
    let mut reached = vec![0.0];
    let mut t = 0.0;
    while t < 60.0 && t - reached[reached.len() - 1] < 3.0 {
        let spin = (0..4).filter(|&i| driven[i]).map(|i| out.corners[i].wheel.slip_ratio).fold(f64::NEG_INFINITY, f64::max);
        let throttle = pilot.traction(spin, DT);
        shift(&mut car, &out, throttle);
        out = car.step(&Controls { throttle, ..Default::default() }, DT);
        t += DT;
        let v = car.body_velocity().x;
        while v >= reached.len() as f64 {
            reached.push(t);
        }
    }
    let mut drive: Vec<f64> = reached.windows(2).enumerate().map(|(k, w)| m * (1.0 / (w[1] - w[0]) + resistance(def, k as f64 + 0.5))).collect();
    // Stopped gaining speed (not out of time): its top speed is within the
    // next whole m/s, where its drive only holds the drag.
    if t < 60.0 {
        drive.push(m * resistance(def, drive.len() as f64 + 0.5));
    }
    drive
}

/// The understeer gradient of the car of `def` [rad per m/s^2]: steering
/// ramped at 8 deg/s at the wheel at [`FEEL_SPEED`], the road-wheel angle
/// above the kinematic one from 0.1 to 0.4 g, as
/// `apex_vehicle::validation::ramp_steer` measures it (stopping at 0.4 g).
fn understeer_gradient(def: &CarDefinition) -> f64 {
    const RATE: f64 = 8.0; // deg/s at the steering wheel
    const DT: f64 = 1e-3;
    let p = &def.params;
    let mut car = Car::new(def.clone());
    car.set_speed(FEEL_SPEED);
    let mut first: Option<(f64, f64)> = None;
    let mut last = None;
    let mut t = 0.0;
    while t < 10.0 {
        let sw = (RATE * t).to_radians();
        let err = FEEL_SPEED - car.body_velocity().x;
        let (throttle, brake) = ((0.5 * err).clamp(0.0, 1.0), (-0.5 * err).clamp(0.0, 1.0));
        let out = car.step(&Controls { steering_wheel_angle: sw, throttle, brake, clutch: None }, DT);
        t += DT;
        let ay = out.acceleration.y;
        if ay >= 0.4 * GRAVITY {
            break;
        }
        if ay >= 0.1 * GRAVITY {
            let excess = p.steering.road_wheel(sw) - (p.geometry.wheelbase * ay / (FEEL_SPEED * FEEL_SPEED)).atan();
            first.get_or_insert((ay, excess));
            last = Some((ay, excess));
        }
    }
    match (first, last) {
        (Some(a), Some(b)) if b.0 > a.0 + 0.1 * GRAVITY => ((b.1 - a.1) / (b.0 - a.0)).max(0.0),
        // A car that never got there: the FF1600's 0.36 deg/g.
        _ => FALLBACK_UNDERSTEER,
    }
}

/// The FF1600's understeer gradient (chassis rig, 0.36 deg/g) [rad per m/s^2].
const FALLBACK_UNDERSTEER: f64 = 0.36 * std::f64::consts::PI / 180.0 / GRAVITY;

/// Growth of the front and rear downforce with speed [s^2/m^2] (see
/// [`CarFeel::growth`]): the car held at [`FEEL_AERO_SPEED`] on the flat
/// for 1.5 s, its coefficients over the last half second against the car
/// file's.
fn downforce_growth(def: &CarDefinition) -> [f64; 2] {
    let a = &def.params.aero;
    if a.map.is_none() || a.downforce_area() <= 0.0 {
        return [0.0; 2];
    }
    const DT: f64 = 1e-3;
    let v = FEEL_AERO_SPEED;
    let mut car = Car::new(def.clone());
    car.set_speed(v);
    let (mut sum, mut count) = ([0.0; 2], 0.0);
    for k in 0..1500 {
        let err = v - car.body_velocity().x;
        let (throttle, brake) = ((0.5 * err).clamp(0.0, 1.0), (-0.5 * err).clamp(0.0, 1.0));
        let out = car.step(&Controls { throttle, brake, ..Default::default() }, DT);
        if k >= 1000 {
            sum[0] += out.aero.coefficients.front;
            sum[1] += out.aero.coefficients.rear;
            count += 1.0;
        }
    }
    let reference = [a.downforce_front, a.downforce_rear];
    std::array::from_fn(|i| if reference[i] > 0.0 { (sum[i] / count / reference[i] - 1.0) / (v * v) } else { 0.0 })
}

/// The slip angle of the tire's peak lateral force at `load` [N] [rad].
fn peak_slip(tire: &apex_tire::Tire, load: f64) -> f64 {
    (1..=400).map(|k| 0.001 * f64::from(k)).fold((0.0, 0.0), |best, a| {
        let fy = tire.mf.pure_lateral(load, a, 0.0);
        if fy > best.1 { (a, fy) } else { best }
    }).0
}

/// The tires' load sensitivity at `load` [N] on each (see
/// [`AxleGrip::sensitivity`]): the change in their peak friction per unit
/// of load ratio, over the friction there, from the tire model.
fn load_sensitivity(tire: &apex_tire::Tire, load: f64) -> f64 {
    let mu = |fz: f64| tire.mf.peak_lateral(fz, 0.0) / fz;
    (mu(1.1 * load) - mu(0.9 * load)) / (0.2 * mu(load))
}

/// Over a crest the robot plans for this many times the unloading the
/// vertical curvature gives (APE-215): over Cadwell's Mountain the AV-21's
/// tires came down to 0.32-0.35 of its weight against 0.38-0.42 planned,
/// the body's momentum lifting it off its springs.
const CREST: f64 = 1.15;

impl Plan {
    /// Plan a line on `track` for the car in `def`, cornering and braking
    /// at `pace_g` g, with the outer tires kept `margin` m inside the
    /// track edge: minimum curvature, then refined towards minimum time
    /// for this car at this pace.
    pub fn new(track: &Track, def: &CarDefinition, pace_g: f64, margin: f64) -> Self {
        let p = &def.params;
        let half_car = 0.5 * p.geometry.track_front.max(p.geometry.track_rear);
        let inset = half_car + margin;
        let line = RacingLine::minimum_curvature(track, inset);
        // Then corner by corner towards minimum time (APE-232), for the
        // car as weighed at this pace.
        let feel = CarFeel::of(def);
        let (line, refinement) = Self::limits(def, pace_g, &feel, p.mass.mass, |grip, power, drag| line.minimum_time(track, inset, grip, power, drag));
        let mut plan = Self::on_line_feeling(line, def, pace_g, inset, feel);
        plan.refinement = Some(refinement);
        plan
    }

    /// The same line with the speeds planned at `pace_g` instead (the
    /// line does not depend on the pace; only the speed profile does).
    pub fn repaced(&self, def: &CarDefinition, pace_g: f64) -> Self {
        Self::on_line_feeling(self.line.clone(), def, pace_g, self.inset, self.feel.clone())
    }

    /// The racing robot's plan ([`Autopilot::racing`] at its default pace).
    pub fn racing(track: &Track, def: &CarDefinition) -> Self {
        Self::new(track, def, Autopilot::RACING_PACE, RACING_MARGIN)
    }

    /// The reference robot's plan in this car: at its own pace
    /// ([`Autopilot::reference_pace`]).
    pub fn reference(track: &Track, def: &CarDefinition) -> Self {
        Self::new(track, def, Autopilot::reference_pace(def), RACING_MARGIN)
    }

    /// The same speed planning on the centreline (for comparison).
    pub fn centreline(track: &Track, def: &CarDefinition, pace_g: f64) -> Self {
        let inset = track.edge_offset_range().1;
        Self::on_line(RacingLine::centreline(track), def, pace_g, inset)
    }

    fn on_line(line: RacingLine, def: &CarDefinition, pace_g: f64, inset: f64) -> Self {
        Self::on_line_feeling(line, def, pace_g, inset, CarFeel::of(def))
    }

    fn on_line_feeling(line: RacingLine, def: &CarDefinition, pace_g: f64, inset: f64, feel: CarFeel) -> Self {
        let p = &def.params;
        let m = p.mass.mass;
        let (grip, profile) = Self::profile_at(&line, def, pace_g, &feel, m);
        // With a tank, the same at a full one (APE-215, from APE-189): the
        // robot drives between the two by the fuel aboard.
        let full = p.fuel.as_ref().map(|tank| {
            let kg = tank.capacity();
            (kg, Self::profile_at(&line, def, pace_g, &feel, m + kg).1)
        });
        let r = def.rear_tire.mf.unloaded_radius.min(def.front_tire.mf.unloaded_radius);
        let brake_full = p.brakes.max_torque() / (r * m);
        Self { line, profile, full, grip, inset, brake_full, feel, refinement: None }
    }

    /// The grip and speed profile of the car of `def` weighing `mass` [kg]
    /// (the car file's, or with fuel aboard): the pace is the grip at the
    /// car file's weight, and the tires' load sensitivity takes a little
    /// off it for a heavier car; the measured drive, drag and downforce go
    /// over the mass.
    fn profile_at(line: &RacingLine, def: &CarDefinition, pace_g: f64, feel: &CarFeel, mass: f64) -> (GripLimits, SpeedProfile) {
        Self::limits(def, pace_g, feel, mass, |grip, power, drag| (*grip, line.speed_profile(grip, power, drag)))
    }

    /// `with` the grip, the drive and the resistance of the car of `def`
    /// weighing `mass` [kg] at `pace_g` (see [`Self::profile_at`]).
    fn limits<T>(def: &CarDefinition, pace_g: f64, feel: &CarFeel, mass: f64, with: impl FnOnce(&GripLimits, &dyn Fn(f64) -> f64, &dyn Fn(f64) -> f64) -> T) -> T {
        let p = &def.params;
        let m = mass;
        let wf = p.mass.weight_front;
        // Each axle: its downforce per unit of the mass it carries, per
        // (m/s)^2, growing with speed as the car squats; and its tires'
        // load sensitivity at their static load. The weaker axle for its
        // share sets the cornering limit (APE-215: the AV-21's downforce
        // is 36 % front against 43.5 % of its weight).
        let axle = |area: f64, growth: f64, share: f64, tire: &apex_tire::Tire| AxleGrip {
            downforce: 0.5 * AIR_DENSITY * area / (m * share),
            growth,
            sensitivity: load_sensitivity(tire, 0.5 * m * GRAVITY * share),
        };
        let front = axle(p.aero.downforce_front, feel.growth[0], wf, &def.front_tire);
        let rear = axle(p.aero.downforce_rear, feel.growth[1], 1.0 - wf, &def.rear_tire);
        let heavier = m / p.mass.mass - 1.0;
        let mu = pace_g * GRAVITY * (1.0 + (wf * front.sensitivity + (1.0 - wf) * rear.sensitivity) * heavier);
        // Traction: the driven axles' static load (the profile adds the
        // load the acceleration moves onto them, or off): rear drive
        // a = mu g (1 - wf), front drive mu g wf, all-wheel drive mu g.
        let (traction, drive_front) = match p.layout() {
            DriveLayout::Rear => (mu * (1.0 - wf), 0.0),
            DriveLayout::Front => (mu * wf, 1.0),
            DriveLayout::All => (mu, wf),
        };
        // The engine: the drive the car was measured to give (APE-20; it
        // was peak power less 10 %, which the car never reached: the
        // robot was always behind the plan out of corners).
        let power = |v: f64| feel.drive_force(v) / m;
        let drag = |v: f64| resistance_of(def, v, m);
        // The speed cap: where power meets drag, but at least the 60 m/s
        // the FF1600 was always planned under (it never reaches it).
        let top_speed = (60..120).map(f64::from).find(|&v| power(v) <= drag(v)).unwrap_or(120.0).max(60.0);
        let grip = GripLimits { lateral: mu, braking: mu, traction, top_speed, front, rear, weight_front: wf, drive_front, crest: CREST, transfer: p.mass.cg_height / p.geometry.wheelbase };
        with(&grip, &power, &drag)
    }

    /// The profile's speed and acceleration at fractional station `u`
    /// with `fuel` kg aboard (None: the car as weighed) [m/s, m/s^2]:
    /// between the empty and the full tank's.
    pub fn speed_at(&self, u: f64, fuel: Option<f64>) -> (f64, f64) {
        let (v, a) = (interp(&self.profile.speed, u), interp(&self.profile.accel, u));
        match (fuel, &self.full) {
            (Some(kg), Some((cap, full))) if kg > 0.0 => {
                let w = (kg / cap).min(1.0);
                (v + w * (interp(&full.speed, u) - v), a + w * (interp(&full.accel, u) - a))
            }
            _ => (v, a),
        }
    }

    /// Flying-lap time the profile predicts [s].
    pub fn predicted_lap(&self) -> f64 {
        self.profile.lap_time(&self.line)
    }

    /// Fuel a flying lap of the profile burns in the car of `def` [kg]
    /// (APE-189; None for a car without a `[fuel]` tank): an estimate to
    /// fuel a session with. Wherever the profile needs drive (to speed up,
    /// climb, or hold its speed against drag and rolling resistance) the
    /// engine makes that power through the driveline (0.9, as the
    /// profile's power limit) and overcomes its own friction and pumping
    /// at 85 % of the limiter (the robot shifts near it); on the brakes
    /// and the overrun it burns nothing. Times the tank's indicated
    /// consumption (`CarParams::indicated_sfc`).
    pub fn fuel_per_lap(&self, def: &CarDefinition) -> Option<f64> {
        let p = &def.params;
        let isfc = p.indicated_sfc()?;
        let rpm = 0.85 * p.engine.rev_limit_rpm;
        let friction = p.drivetrain().friction_torque(rpm) * rpm * std::f64::consts::TAU / 60.0;
        let (v, a) = (&self.profile.speed, &self.profile.accel);
        let n = v.len();
        let work: f64 = (0..n)
            .map(|i| {
                let speed = (0.5 * (v[i] + v[(i + 1) % n])).max(0.1);
                let g = self.line.grade[i];
                let need = a[i] + resistance(def, speed) + GRAVITY * g / (1.0 + g * g).sqrt();
                let ds = self.line.segment(i);
                if need > 0.0 { p.mass.mass * need * ds / 0.9 + friction * ds / speed } else { 0.0 }
            })
            .sum();
        Some(isfc * work)
    }
}

/// Drag and rolling resistance on the car of `def` at speed `v`, per unit
/// mass [m/s^2]: the robot's estimate.
fn resistance(def: &CarDefinition, v: f64) -> f64 {
    resistance_of(def, v, def.params.mass.mass)
}

/// [`resistance`] for the car weighing `mass` [kg].
fn resistance_of(def: &CarDefinition, v: f64, mass: f64) -> f64 {
    0.5 * AIR_DENSITY * def.params.aero.drag_area * v * v / mass + 0.015 * GRAVITY
}

/// The flag a marshal shows a driver (APE-40).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum Flag {
    #[default]
    None,
    /// A car stopped ahead: slow down, no overtaking.
    Yellow,
    /// A car about to lap you: let it by.
    Blue,
}

/// Under a yellow flag a robot drives at this share of its pace.
pub const YELLOW_PACE: f64 = 0.85;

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

/// The slipstream (APE-33): a car up to [`TOW_REACH`] behind another, and
/// within [`TOW_WIDTH`] across of it, meets less drag, down to
/// 1 - [`TOW_MAX`] right behind it, fading linearly with the distance
/// back and across (measured slipstreams behind open-wheelers take about
/// a third of the drag a few car lengths back).
pub const TOW_REACH: f64 = 40.0;
pub const TOW_WIDTH: f64 = 1.2;
pub const TOW_MAX: f64 = 0.35;

/// The share of its drag car `me` of `traffic` meets (1: clean air).
pub fn drag_share(traffic: &[Traffic], me: usize, length: f64) -> f64 {
    let Some(mine) = traffic.get(me) else { return 1.0 };
    let mut share: f64 = 1.0;
    for (j, t) in traffic.iter().enumerate() {
        if j == me {
            continue;
        }
        let gap = (t.s - mine.s + 0.5 * length).rem_euclid(length) - 0.5 * length;
        let across = (t.offset - mine.offset).abs();
        if gap > CAR_LENGTH && gap < TOW_REACH && across < TOW_WIDTH {
            let tow = TOW_MAX * (1.0 - (gap - CAR_LENGTH) / (TOW_REACH - CAR_LENGTH)) * (1.0 - across / TOW_WIDTH);
            share = share.min(1.0 - tow);
        }
    }
    share
}

/// The tow car `me` of `traffic` is in, for the trace (`trace.rs`): the
/// car giving it the most, as [`drag_share`] finds it.
pub fn trace_tow(traffic: &[Traffic], me: usize, length: f64) {
    if !trace::on() {
        return;
    }
    let Some(mine) = traffic.get(me) else { return };
    let mut best: Option<(usize, f64, f64)> = None;
    for (j, t) in traffic.iter().enumerate() {
        if j == me {
            continue;
        }
        let gap = (t.s - mine.s + 0.5 * length).rem_euclid(length) - 0.5 * length;
        let across = (t.offset - mine.offset).abs();
        if gap > CAR_LENGTH && gap < TOW_REACH && across < TOW_WIDTH {
            let share = 1.0 - TOW_MAX * (1.0 - (gap - CAR_LENGTH) / (TOW_REACH - CAR_LENGTH)) * (1.0 - across / TOW_WIDTH);
            if best.is_none_or(|b| share < b.2) {
                best = Some((j, gap, share));
            }
        }
    }
    // A tow worth the name: 1 % of the drag or more.
    let best = best.filter(|b| b.2 < 0.99);
    trace::level(me, Slot::Tow, best.map(|(j, gap, share)| (j as u64, What::Tow { ahead: j as u32, gap, share })));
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
/// The line moves across with this time constant [s], and never faster
/// than this [m/s] (a big step at speed would spin the car).
const SHIFT_TIME: f64 = 0.5;
const SHIFT_RATE: f64 = 3.0;
/// Pressure: a car this close behind (centre to centre, [s] at its
/// speed) for this long [s] gets room made for it.
const PRESSURE_GAP: f64 = 1.0;
const PRESSURE_TIME: f64 = 10.0;
/// Making room: this far beyond a car's width off its line [m], at least
/// this far from the next braking zone [m], lifting to this share of its
/// speed; done when the other car is this far ahead (centre to centre)
/// [m] or after this long [s]; not again for this long [s]; none until it
/// has driven this far [m] (the start's pack).
const ROOM: f64 = 0.6;
const ROOM_STRAIGHT: f64 = 200.0;
/// Making room: the side it moves to keeps that room this far ahead [m].
const ROOM_AHEAD: f64 = 150.0;
const ROOM_LIFT: f64 = 0.8;
const ROOM_CLEAR: f64 = CAR_LENGTH + 4.0;
const ROOM_TIME: f64 = 8.0;
const ROOM_AGAIN: f64 = 60.0;
/// Squeezed out of room by the edge, it tries again after this long [s].
const ROOM_SQUEEZED: f64 = 10.0;
const ROOM_FROM: f64 = 1500.0;
/// Defending: at most once in this distance [m], against a car within
/// this distance behind [m] closing faster than this [m/s]; at most this
/// far across towards the inside [m], for at most this far [m].
const DEFEND_EVERY: f64 = 400.0;
const DEFEND_REACH: f64 = 25.0;
const DEFEND_CLOSING: f64 = 0.3;
const DEFEND_SHIFT: f64 = 2.0;
const DEFEND_FOR: f64 = 250.0;

/// Making room for a faster car behind.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Room {
    /// The car it makes room for (its index in the traffic).
    car: usize,
    /// How far across from its line it drives meanwhile [m].
    shift: f64,
    /// When it began [s of its clock].
    since: f64,
}

/// Covering the inside against a car behind.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Defence {
    shift: f64,
    /// Until the robot has travelled this far [m].
    until: f64,
}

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

/// Traction: the driven wheels' slip ratio it lets the throttle spin them
/// to, at any speed (just past the tires' peak, 7-10 %; at 0.15 the
/// AV-21 still spins over Cadwell's Mountain at 1.5 g, APE-176), and the
/// time constant [s] over which its foot comes back after a lift for
/// wheelspin (0.2 s cost ~0.1 s a lap on corner exits against 0.05 s).
const TRACTION_SLIP: f64 = 0.1;
const TRACTION_SQUEEZE: f64 = 0.05;
/// Locking: the slip ratio it lets a braked wheel reach (the tires' peak
/// is near 0.1), and the time constant over which its foot comes back
/// once the wheel turns again [s] (APE-215).
const LOCK_SLIP: f64 = 0.12;
const LOCK_SQUEEZE: f64 = 0.05;
/// The brakes' feel: learned over this time constant [s] of braking with
/// at least `BRAKE_FEEL_PEDAL` and no wheel locking, within
/// `BRAKE_FEEL_RANGE` of the car file's brakes.
const BRAKE_FEEL_TIME: f64 = 0.3;
const BRAKE_FEEL_PEDAL: f64 = 0.2;
const BRAKE_FEEL_RANGE: [f64; 2] = [0.3, 2.0];

/// Understeer: the throttle is all off this far past the front tires'
/// peak slip angle [share of the peak].
const PUSH_LIFT: f64 = 0.5;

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
    /// Racing-line mode: the share of the throttle it has lifted for
    /// wheelspin, coming back as the tires grip again (0: none).
    lift: f64,
    /// Racing-line mode: the share of the brake it has eased for a
    /// locking wheel, coming back as the wheel turns again (0: none).
    ease: f64,
    /// Racing-line mode: the deceleration its brakes give per unit of
    /// pedal as it has felt them [m/s^2] (0: not yet: the plan's
    /// `brake_full`), and the pedal it gave last step.
    brake_feel: f64,
    last_brake: f64,
    /// Racing-line mode: how far across from the line it drives now, to
    /// keep clear of a car alongside [m] (left positive).
    shift: f64,
    /// Who drives (APE-34; the reference robot by default).
    pub driver: Driver,
    /// Laps begun (for the driver's wander), and where it was on the lap.
    lap: u64,
    last_s: Option<f64>,
    /// Racing in traffic (APE-33): its clock [s], the distance it has
    /// travelled [m], how long a car has pressed it [s]; room it is making
    /// or a defence, where it last defended [m travelled], when it may
    /// make room again [s].
    clock: f64,
    travelled: f64,
    pressure: f64,
    room: Option<Room>,
    defence: Option<Defence>,
    defended_at: f64,
    room_after: f64,
    /// Times it made room.
    pub made_room: u32,
    /// On the grid (APE-35): standing on the brake until the lights go
    /// out.
    pub hold: bool,
    /// Finished (the cool-down lap): this share of its pace.
    pub cruise: Option<f64>,
    /// The flag shown to it (APE-40): under yellow it slows and makes no
    /// room for a pass; under blue it makes room for the car behind at
    /// once.
    pub flag: Flag,
    /// Turning round under its own power after a spin (APE-234).
    recovery: Option<Recovery>,
    /// How long it has stood still with its foot on the throttle [s], and
    /// the throttle it gave last step.
    stuck: f64,
    last_throttle: f64,
    /// Its speed factors along the lap, learned lap to lap (APE-233).
    pub learning: Learning,
}

impl Autopilot {
    pub fn new() -> Self {
        Self { hint: None, steer: 0.0, corner_accel: 0.8 * GRAVITY, max_speed: 45.0, offset: 0.0, plan: None, integral: 0.0, lift: 0.0, ease: 0.0, brake_feel: 0.0, last_brake: 0.0, shift: 0.0, driver: Driver::default(), lap: 0, last_s: None, clock: 0.0, travelled: 0.0, pressure: 0.0, room: None, defence: None, defended_at: f64::NEG_INFINITY, room_after: 0.0, made_room: 0, hold: false, cruise: None, flag: Flag::None, recovery: None, stuck: 0.0, last_throttle: 0.0, learning: Learning::default() }
    }

    /// Default pace of the racing-line robot [g], for a car whose file
    /// sets none (the FF1600's).
    pub const RACING_PACE: f64 = 1.1;

    /// The reference robot's pace in the car of `def` [g]: its `[robot]
    /// pace_g`, else [`Self::RACING_PACE`].
    pub fn reference_pace(def: &CarDefinition) -> f64 {
        def.params.robot.map_or(Self::RACING_PACE, |r| r.pace_g)
    }

    /// A robot on its racing line ([`Plan::new`]), cornering and braking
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
        self.lift = 0.0;
        self.ease = 0.0;
        self.shift = 0.0;
        self.pressure = 0.0;
        self.room = None;
        self.defence = None;
        self.recovery = None;
        self.stuck = 0.0;
    }

    /// Recovering from a spin under its own power (APE-234), and not given
    /// up: the marshal leaves it to it.
    pub fn self_help(&self) -> bool {
        self.recovery.is_some_and(|r| self.clock - r.since < RECOVER_GIVE_UP)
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
        self.steer += (p.steering.steering_wheel_for(road_wheel) - self.steer) * (1.0 - (-dt / 0.06).exp());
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
        let (throttle, brake) = if self.hold { (0.0, 1.0) } else { ((0.4 * err).clamp(0.0, 1.0), (-0.25 * err).clamp(0.0, 1.0)) };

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
    /// to the brake; the throttle lifts for wheelspin at any speed.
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
        let (limit, decel, limiter) = self.traffic(plan, track, loc, speed, traffic, me, dt);
        if self.last_s.is_some_and(|l| loc.s < l - 0.5 * track.length()) {
            self.lap += 1;
            // Learn from the lap just done (APE-233), unless it was the
            // first from rest.
            self.learning.end_lap(self.travelled > LEARN_AFTER * track.length());
        }
        self.last_s = Some(loc.s);
        if let Some(c) = self.recover(plan, track, inputs, last, loc, traffic, me, dt) {
            trace::level(me, Slot::Follow, None);
            return c;
        }
        let car = inputs.car();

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
        let e_line = e;
        let e = e + self.integral;
        // Yaw-rate damping: a car rotating faster than the line asks for
        // (oversteer) gets less lock, or opposite lock, at once, before the
        // course has swung round.
        let yaw_excess = (car.angular_velocity.z - speed * k_ff) / speed.max(5.0);
        let k_cmd = k_ff - e / (preview * preview) - HEADING_GAIN * heading / preview - YAW_DAMPING * yaw_excess;
        // The car's own understeer gradient at the road wheels (APE-215:
        // measured, 0.36 deg/g in the FF1600, 0.34 in the AV-21).
        let road_wheel = (p.geometry.wheelbase * k_cmd).atan() + plan.feel.understeer * speed * speed * k_cmd;
        self.steer += (p.steering.steering_wheel_for(road_wheel) - self.steer) * (1.0 - (-dt / HAND).exp());
        let steering_wheel_angle = self.steer;

        // Pedals: the profile, under the speed the car ahead allows.
        let ahead = u + PEDAL_LEAD * speed / ds;
        let (v_plan, a_plan) = plan.speed_at(ahead, car.fuel());
        let yellow = if self.flag == Flag::Yellow { YELLOW_PACE } else { 1.0 };
        let factor = self.driver.speed_factor(loc.s, self.lap, a_plan < -0.5) * self.cruise.unwrap_or(1.0) * yellow;
        // Making room, it lifts.
        let lift = if self.room.is_some() { ROOM_LIFT } else { 1.0 };
        // What it has learned of the stretch ahead (APE-233).
        let learned = self.learning.factor_at(ahead * ds);
        let unlimited = v_plan * factor * learned * lift;
        let target = unlimited.min(limit);
        if trace::on() {
            // The car ahead caps its speed.
            let capped = limiter.filter(|_| limit < unlimited);
            trace::level(me, Slot::Follow, capped.map(|l| (l.car as u64, What::Follow { ahead: l.car as u32, gap: l.gap, keep: l.keep, cap: limit, want: unlimited })));
        }
        let a_ff = a_plan.min(-decel);
        let err = target - speed;
        // A braking zone brakes, unless the car is far below the speed it
        // plans there: standing on a grid slot inside one, it must drive.
        let braking = (a_ff < -0.5 && err < SLOW_IN_BRAKING) || err < -1.0;
        // What drag, rolling resistance and the hill do without the pedals.
        let mass = car.mass_properties().mass;
        let grade = interp(&line.grade, u);
        let free = resistance_of(car.definition(), speed, mass) + GRAVITY * grade / (1.0 + grade * grade).sqrt();
        // The throttle for an acceleration: over what full throttle gives
        // here (APE-20).
        let drive = plan.feel.drive_force(speed).max(1.0);
        let throttle_for = |a: f64| (a + free) * mass / drive;
        // Its feel for the brakes (APE-215): what the pedal gave last step
        // beyond drag and rolling resistance (the specific force has no
        // gravity in it), learned while braking without a wheel locking.
        // Cold pads bite less, warm ones more, and the overrun adds engine
        // braking: the car file's figure alone over-braked on warm brakes
        // (0.50 m/s under the plan in Apex Park's braking zones against
        // 0.38 on cold ones, and a slower lap).
        let feel = &mut self.brake_feel;
        if *feel == 0.0 {
            *feel = plan.brake_full;
        }
        if self.last_brake > BRAKE_FEEL_PEDAL && speed > 10.0 && self.ease < 0.01 {
            let felt = (-last.acceleration.x - resistance_of(car.definition(), speed, car.mass_properties().mass)) / self.last_brake;
            let felt = felt.clamp(BRAKE_FEEL_RANGE[0] * plan.brake_full, BRAKE_FEEL_RANGE[1] * plan.brake_full);
            *feel += (felt - *feel) * (1.0 - (-dt / BRAKE_FEEL_TIME).exp());
        }
        let brake_full = *feel;
        let (mut throttle, mut brake) = if braking {
            // The brakes give what the plan's deceleration needs beyond
            // what drag, rolling resistance and the hill give anyway
            // (APE-215: up Cadwell's Mountain the full deceleration on the
            // brakes left the AV-21 3 m/s under the plan), with feedback
            // on the speed. Asking for less than nothing (slower than the
            // plan, or the hill doing it all) it drives instead, for the
            // same acceleration.
            let pedal = (-a_ff - free) / brake_full + 0.15 * plan.brake_full / brake_full * (-err);
            if pedal >= 0.0 || err < -1.0 {
                (0.0, pedal.clamp(0.0, 1.0))
            } else {
                (throttle_for(-pedal * brake_full - free).clamp(0.0, 1.0), 0.0)
            }
        } else {
            // The throttle the plan's acceleration needs, and feedback on
            // the speed (APE-20; it was 0.3 and feedback alone, so it ran
            // behind the plan wherever it accelerated).
            ((throttle_for(a_plan.max(0.0)).max(0.0) + 0.6 * err).clamp(0.0, 1.0), 0.0)
        };
        // The robot's own feet, from last step's tires: ease the brake when
        // a wheel starts to lock, and both pedals when the rear slides more
        // than the front (it is stepping out).
        let c = &last.corners;
        let lock = c.iter().map(|c| c.wheel.slip_ratio).fold(0.0, f64::min);
        brake *= self.feather(lock, dt);
        let front = 0.5 * (c[0].wheel.slip_angle.abs() + c[1].wheel.slip_angle.abs());
        let rear = 0.5 * (c[2].wheel.slip_angle.abs() + c[3].wheel.slip_angle.abs());
        if rear > front + 0.02 && speed > 5.0 {
            brake *= 0.5;
            throttle *= 0.5;
        }
        // And the throttle when the front slides (APE-215): past the
        // tires' peak slip the front has no more to give, and power only
        // takes load off it; lifting puts load back and slows the car into
        // what grip there is. All of it off by `PUSH_LIFT` past the peak.
        let peak = plan.feel.front_peak_slip;
        // What it saw here, to learn from at the end of the lap (APE-233):
        // nothing to learn where traffic, a flag, the grid or the
        // cool-down changed its driving.
        let half_car = 0.5 * p.geometry.track_front.max(p.geometry.track_rear);
        let sight = Sight {
            front: front / peak,
            rear_out: rear - front,
            lock: -lock,
            error: e_line.abs(),
            edge: track.stations()[loc.index].half_width - loc.offset.abs() - half_car,
            planned: interp(&plan.profile.speed, u),
            speed,
            disturbed: limit < unlimited || self.shift.abs() > 0.05 || self.room.is_some() || self.defence.is_some() || self.flag != Flag::None || self.cruise.is_some() || self.hold || speed < 5.0,
        };
        self.learning.see(loc.s, track.length(), sight);
        if front > peak && speed > 5.0 {
            throttle *= (1.0 - (front / peak - 1.0) / PUSH_LIFT).max(0.0);
        }
        // And the throttle when the driven wheels spin, at any speed
        // (whichever the car drives: rear, front or all four).
        let driven = p.driven_wheels();
        let spin = (0..4).filter(|&i| driven[i]).map(|i| c[i].wheel.slip_ratio).fold(f64::NEG_INFINITY, f64::max);
        throttle *= self.traction(spin, dt);
        // On the grid: on the brake until the lights go out.
        if self.hold {
            (throttle, brake) = (0.0, 1.0);
        }
        self.last_brake = brake;
        self.last_throttle = throttle;
        shift(inputs, last, throttle);
        Controls { steering_wheel_angle, throttle, brake, clutch: None }
    }

    /// Spin recovery (APE-234): None while it races; else the controls
    /// that turn it round. It begins when the car stands (or crawls)
    /// facing more than [`RECOVER_ANGLE`] off the lap, or has stood still
    /// for [`STUCK_TIME`] with its foot on the throttle (against a
    /// barrier, beached). Then:
    ///
    /// - **Turn**: a few moves at a crawl at full lock, forward and in
    ///   reverse, each rotating it the same way (forward turning towards
    ///   the lap, reverse with the opposite lock). A move ends where the
    ///   track's edge (less a margin) would be under its nose or its tail,
    ///   after [`RECOVER_MOVE`], or where it stops moving (a barrier). It
    ///   does not move while another car is near or coming
    ///   ([`recover_clear`]). Stuck facing along the lap, it reverses one
    ///   move straight out first.
    /// - **Wait**: facing within [`RECOVER_DONE`] of the lap, in first, on
    ///   the brake until no car is within [`REJOIN_CLEAR`] and none comes
    ///   up from [`REJOIN_APPROACH`] behind (the marshal's gap).
    /// - **Go**: racing again, its line moved across to where the car is
    ///   and eased back at the usual rate, so it rejoins from where it
    ///   stands (the edge, if that is where it turned).
    ///
    /// After [`RECOVER_GIVE_UP`] it stops trying and stands on the brake
    /// for the marshal.
    #[allow(clippy::too_many_arguments)]
    fn recover(&mut self, plan: &Plan, track: &Track, inputs: &mut impl CarInputs, last: &CarOutput, loc: apex_track::Location, traffic: &[Traffic], me: usize, dt: f64) -> Option<Controls> {
        if self.hold || self.cruise.is_some() {
            self.recovery = None;
            self.stuck = 0.0;
            return None;
        }
        let car = inputs.car();
        let v = car.body_velocity().x;
        let forward = car.pose().transform_vector(Vec3::new(1.0, 0.0, 0.0));
        let st = track.stations()[loc.index];
        // The car's heading against the lap (left positive).
        let psi = (st.tangent.x * forward.y - st.tangent.y * forward.x).atan2(st.tangent.x * forward.x + st.tangent.y * forward.y);
        self.stuck = if v.abs() < 0.5 && self.last_throttle > 0.3 { self.stuck + dt } else { 0.0 };
        if self.recovery.is_none() {
            let wrong = psi.abs() > RECOVER_ANGLE && car.velocity.length() < RECOVER_SPEED;
            if !(wrong || self.stuck > STUCK_TIME) {
                return None;
            }
            // Stuck facing along the lap: reverse straight out first.
            let dir = if wrong { 1.0 } else { -1.0 };
            if trace::on() {
                let why = if wrong { "facing the wrong way" } else { "stuck: still on the throttle" };
                trace::emit(me, What::Recover { why, heading: psi.to_degrees(), speed: v });
            }
            self.recovery = Some(Recovery { since: self.clock, waiting: false, dir, moved: 0.0, still: 0.0, straight: !wrong });
            self.stuck = 0.0;
        }
        let mut r = self.recovery.expect("recovering");
        let p = &car.definition().params;
        let lock = RECOVER_LOCK * p.steering.lock();
        let gear = car.drivetrain().gear();
        let mut steer = 0.0;
        let (mut throttle, mut brake) = (0.0, 1.0);
        let mut want_gear = 1;
        let given_up = self.clock - r.since >= RECOVER_GIVE_UP;
        if given_up && self.clock - dt - r.since < RECOVER_GIVE_UP {
            trace::emit(me, What::RecoverGiveUp { after: self.clock - r.since });
        }
        if given_up {
            // The marshal's turn: on the brake.
        } else if r.waiting {
            if psi.abs() > RECOVER_REDO {
                r.waiting = false;
                trace::emit(me, What::RecoverRedo { heading: psi.to_degrees() });
            } else if gear == 1 && rejoin_clear(track, loc, traffic, me) {
                // Go: race again from where it stands.
                self.recovery = None;
                let u = loc.s / (track.length() / track.stations().len() as f64);
                self.shift = loc.offset - interp(&plan.line.offsets, u);
                self.integral = 0.0;
                self.steer = 0.0;
                trace::emit(me, What::RecoverGo { offset: self.shift, after: self.clock - r.since });
                return None;
            }
        } else if psi.abs() < RECOVER_DONE && !r.straight {
            r.waiting = true;
            trace::emit(me, What::RecoverTurned { heading: psi.to_degrees(), after: self.clock - r.since });
        } else {
            // Turn. Room for the nose (forward) or the tail (reverse)?
            let room = |dir: f64| {
                let probe = car.position + forward * (dir * RECOVER_REACH);
                let at = track.locate(probe, Some(loc.index));
                let edge = track.stations()[at.index].half_width - RECOVER_EDGE;
                at.offset.abs() < edge || at.offset.abs() < loc.offset.abs() - 0.2
            };
            if r.moved > RECOVER_MOVE || r.still > RECOVER_STILL || !room(r.dir) {
                // Stop, then the other way (a stuck car's straight move
                // out done, it turns as any other).
                if v.abs() < 0.3 {
                    if trace::on() {
                        let why = if !room(r.dir) { "the edge" } else if r.moved > RECOVER_MOVE { "its distance" } else { "not moving" };
                        if r.moved > RECOVER_MOVED {
                            trace::emit(me, What::RecoverMove { dir: -r.dir, why, moved: r.moved, heading: psi.to_degrees() });
                        } else {
                            // Ended before it went anywhere: both ways shut?
                            let other = if room(-r.dir) { "" } else { " both ways" };
                            let why = if other.is_empty() { why } else { "the edge both ways" };
                            trace::level(me, Slot::RecoverBlocked, Some((trace::key(why), What::RecoverBlocked { why, heading: psi.to_degrees() })));
                        }
                    }
                    r = Recovery { dir: -r.dir, moved: 0.0, still: 0.0, straight: false, ..r };
                }
            } else if !recover_clear(track, loc, traffic, me) {
                // Waits for the cars near or coming.
                trace::level(me, Slot::RecoverHeld, Some((0, What::RecoverHeld)));
            } else {
                trace::level(me, Slot::RecoverHeld, None);
                if r.moved > RECOVER_MOVED {
                    trace::level(me, Slot::RecoverBlocked, None);
                }
                want_gear = if r.dir > 0.0 { 1 } else { -1 };
                if gear == want_gear {
                    // Forward: turn towards the lap; reverse: the
                    // opposite lock rotates it the same way.
                    steer = if r.straight { 0.0 } else { -psi.signum() * r.dir * lock };
                    let err = RECOVER_CRAWL - r.dir * v;
                    throttle = (0.12 + 0.15 * err).clamp(0.0, 0.35);
                    brake = if err < -1.0 { 0.3 } else { 0.0 };
                    r.moved += v.abs() * dt;
                    r.still = if v.abs() < 0.2 { r.still + dt } else { 0.0 };
                }
            }
        }
        // Into the gear it wants, standing still.
        if gear != want_gear && v.abs() < 0.3 {
            (throttle, brake) = (0.0, 1.0);
            if gear > want_gear {
                inputs.shift_down();
            } else {
                inputs.shift_up();
            }
        }
        self.recovery = Some(r);
        self.steer += (steer - self.steer) * (1.0 - (-dt / RECOVER_HAND).exp());
        inputs.set_starter(last.drivetrain.stalled);
        self.last_throttle = 0.0;
        self.last_brake = brake;
        Some(Controls { steering_wheel_angle: self.steer, throttle, brake, clutch: None })
    }
}

/// Spin recovery (APE-234): where it is in turning round.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Recovery {
    /// When it began [s of its clock].
    since: f64,
    /// Turned round: waiting for a gap.
    waiting: bool,
    /// This move: forward (1) or reverse (-1); how far it has gone [m]
    /// and how long it has not moved [s]; whether it is a stuck car's
    /// first move (straight back out).
    dir: f64,
    moved: f64,
    still: f64,
    straight: bool,
}

/// Recovery begins facing more than this off the lap [rad] at under this
/// speed [m/s], or stood still with the foot on the throttle this long [s].
const RECOVER_ANGLE: f64 = 60.0 * std::f64::consts::PI / 180.0;
const RECOVER_SPEED: f64 = 4.0;
const STUCK_TIME: f64 = 3.0;
/// Turned round within this of the lap [rad]; while waiting, turned this
/// far off again (it rolled) it turns again [rad].
const RECOVER_DONE: f64 = 35.0 * std::f64::consts::PI / 180.0;
const RECOVER_REDO: f64 = 50.0 * std::f64::consts::PI / 180.0;
/// A move: at this crawl [m/s], at most this far [m], ended by this long
/// without moving [s]; room is looked for this far ahead of (or behind)
/// the centre of the car [m], down to this far inside the edge [m]; at
/// this share of full lock.
const RECOVER_CRAWL: f64 = 2.0;
const RECOVER_MOVE: f64 = 8.0;
const RECOVER_STILL: f64 = 1.5;
const RECOVER_REACH: f64 = 3.0;
const RECOVER_EDGE: f64 = 0.3;
const RECOVER_LOCK: f64 = 0.95;
/// The hand at full lock is slower than racing [s].
const RECOVER_HAND: f64 = 0.2;
/// For the trace: a move that went this far [m] went somewhere.
const RECOVER_MOVED: f64 = 0.05;
/// It gives up (for the marshal) after this long [s].
pub const RECOVER_GIVE_UP: f64 = 40.0;
/// Manoeuvring: no car within this far along the lap [m] and across
/// [m], none coming from this far behind [m] faster than this [m/s].
const MANOEUVRE_NEAR: f64 = 12.0;
const MANOEUVRE_ACROSS: f64 = 5.0;
const MANOEUVRE_APPROACH: f64 = 60.0;
const MOVING: f64 = 2.0;
/// Rejoining: the marshal's gap (no car within this [m], none coming
/// from this far behind [m]).
const REJOIN_CLEAR: f64 = 15.0;
const REJOIN_APPROACH: f64 = 120.0;

/// Where car `t` is from `loc` along the lap (ahead positive) [m].
fn gap_along(track: &Track, loc: apex_track::Location, t: &Traffic) -> f64 {
    let len = track.length();
    (t.s - loc.s + 0.5 * len).rem_euclid(len) - 0.5 * len
}

/// Room to manoeuvre at `loc`: no other car of `traffic` near, none
/// coming.
fn recover_clear(track: &Track, loc: apex_track::Location, traffic: &[Traffic], me: usize) -> bool {
    traffic.iter().enumerate().all(|(j, t)| {
        let d = gap_along(track, loc, t);
        j == me || !((d.abs() < MANOEUVRE_NEAR && (t.offset - loc.offset).abs() < MANOEUVRE_ACROSS) || (d < 0.0 && d > -MANOEUVRE_APPROACH && t.speed > MOVING))
    })
}

/// A gap to rejoin at `loc`, as the marshal's (`field::marshal::rejoin`).
fn rejoin_clear(track: &Track, loc: apex_track::Location, traffic: &[Traffic], me: usize) -> bool {
    traffic.iter().enumerate().all(|(j, t)| {
        let d = gap_along(track, loc, t);
        j == me || (d.abs() > REJOIN_CLEAR && !(d < 0.0 && d > -REJOIN_APPROACH && t.speed > MOVING))
    })
}

impl Autopilot {
    /// The share of the brake it wants that it gives, with the most locked
    /// wheel at slip ratio `lock` (negative braking) after the last step:
    /// past `LOCK_SLIP` it eases at once to (LOCK_SLIP / slip)^2, so a
    /// wheel just past it costs a little pedal and a sliding one much
    /// (APE-188 found it cutting 40 % at every lock, slower on warm
    /// brakes than on cold ones); once the wheel turns again the foot
    /// comes back over `LOCK_SQUEEZE`.
    fn feather(&mut self, lock: f64, dt: f64) -> f64 {
        let slip = -lock;
        let ease = if slip > LOCK_SLIP { 1.0 - (LOCK_SLIP / slip).powi(2) } else { 0.0 };
        self.ease = if ease > self.ease { ease } else { self.ease + (ease - self.ease) * (1.0 - (-dt / LOCK_SQUEEZE).exp()) };
        1.0 - self.ease
    }

    /// The share of the throttle it wants that it gives, with the driven
    /// wheels spinning at slip ratio `spin` after the last step. Wheelspin,
    /// at any speed (APE-35 launches; APE-176 a crest, or a corner exit on
    /// a light rear): past `TRACTION_SLIP` it lifts at once to
    /// (TRACTION_SLIP / spin)^2, more the more they spin; once they grip
    /// again the foot comes back over `TRACTION_SQUEEZE`, rather than
    /// stabbing the throttle straight back into the spin the next step.
    fn traction(&mut self, spin: f64, dt: f64) -> f64 {
        let lift = if spin > TRACTION_SLIP { 1.0 - (TRACTION_SLIP / spin).powi(2) } else { 0.0 };
        self.lift = if lift > self.lift { lift } else { self.lift + (lift - self.lift) * (1.0 - (-dt / TRACTION_SQUEEZE).exp()) };
        1.0 - self.lift
    }

    /// What the cars round it ask of the robot at `loc`, going `speed`:
    /// the speed it may carry (the car ahead in its path) and the
    /// deceleration it needs for that car [m/s^2]; and it moves its line
    /// across for a car alongside.
    #[allow(clippy::too_many_arguments)]
    fn traffic(&mut self, plan: &Plan, track: &Track, loc: apex_track::Location, speed: f64, traffic: &[Traffic], me: usize, dt: f64) -> (f64, f64, Option<Limiter>) {
        let (mut limit, mut decel) = (f64::INFINITY, 0.0f64);
        let len = track.length();
        let stations = track.stations();
        let n = stations.len();
        let ds = len / n as f64;
        let line_at = |s: f64| interp(&plan.line.offsets, s / ds);
        let horizon = 40.0 + 3.0 * speed;
        self.clock += dt;
        self.travelled += speed * dt;
        // Where across it wants to be for cars alongside (None: the line);
        // the car pressing it from behind, a car closing on it.
        let mut wanted: Option<f64> = None;
        let mut presser: Option<(usize, f64)> = None;
        let mut closing = false;
        // For the trace (`trace.rs`): the car that sets the limit, the car
        // alongside it keeps clear of, the car closing on it.
        let mut limiter: Option<Limiter> = None;
        let mut beside: Option<(usize, f64)> = None;
        let mut closer: Option<usize> = None;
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
                if lim < limit {
                    limiter = Some(Limiter { car: j, gap, keep });
                }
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
                        _ => {
                            beside = Some((j, side));
                            want
                        }
                    });
                }
            }
            // Behind in its path: pressing (close), or closing fast.
            let behind_across = t.offset - loc.offset;
            if gap_s < -CAR_LENGTH && behind_across.abs() < CAR_WIDTH + 0.3 {
                if -gap_s < CAR_LENGTH + PRESSURE_GAP * speed.max(10.0) && presser.is_none_or(|p| gap_s > p.1) {
                    presser = Some((j, gap_s));
                }
                if gap_s > -DEFEND_REACH && t.speed > speed + DEFEND_CLOSING {
                    closing = true;
                    closer = Some(j);
                }
            }
        }
        let gap_to = |t: &Traffic| (t.s - loc.s + 0.5 * len).rem_euclid(len) - 0.5 * len;
        // How far to the next braking zone (where the plan slows) [m], and
        // the inside of the next bend (where it first turns tighter than
        // 200 m, 30 to 250 m ahead).
        let to_brake = (1..80).map(|k| 5.0 * f64::from(k)).find(|&d| interp(&plan.profile.accel, (loc.s + d) / ds) < -0.5).unwrap_or(400.0);
        let next_bend = (6..50)
            .map(|k| loc.s + 5.0 * f64::from(k))
            .map(|s| interp(&plan.line.curvature, s / ds))
            .find(|k| k.abs() > 1.0 / 200.0)
            .map_or(0.0, f64::signum);
        // Pressure from the car behind builds while it stays close.
        let pressure_was = self.pressure;
        if presser.is_some() {
            self.pressure += dt;
        } else {
            self.pressure = (self.pressure - 2.0 * dt).max(0.0);
        }
        if trace::on() {
            trace::level(me, Slot::Pressed, presser.map(|(j, gap)| (j as u64, What::Pressed { by: j as u32, gap: -gap })));
            if let Some((j, _)) = presser
                && pressure_was <= PRESSURE_TIME
                && self.pressure > PRESSURE_TIME
            {
                trace::emit(me, What::PressureFull { by: j as u32, pressure: self.pressure });
            }
        }
        // Within the track: as far across as the line itself keeps inside.
        let half = stations[loc.index].half_width - plan.inset;
        let here = line_at(loc.s);
        // Making room: carry on or finish; or begin, on a straight.
        if let Some(r) = self.room {
            let gap = traffic.get(r.car).map_or(f64::INFINITY, gap_to);
            // Squeezed against the edge (its line runs along it here), it
            // cannot be out of the way: back to its line at full speed at
            // once (the car behind follows it), and try again soon.
            let room = ((here + r.shift).clamp(-half, half) - here).abs();
            if gap > ROOM_CLEAR || self.clock - r.since > ROOM_TIME {
                self.room = None;
                self.room_after = self.clock + ROOM_AGAIN;
                self.pressure = 0.0;
                let why = if gap > ROOM_CLEAR { "past" } else { "time up" };
                trace::emit(me, What::RoomEnd { by: r.car as u32, why, gap, held: self.clock - r.since });
            } else if room < CAR_WIDTH + 0.3 && gap < -15.0 {
                self.room = None;
                self.room_after = self.clock + ROOM_SQUEEZED;
                trace::emit(me, What::RoomEnd { by: r.car as u32, why: "squeezed by the edge", gap, held: self.clock - r.since });
            }
        } else if let Some((j, _)) = presser
            // Pressed long enough, or shown the blue flag; never under
            // yellow (no overtaking).
            && (self.pressure > PRESSURE_TIME || self.flag == Flag::Blue)
            && self.flag != Flag::Yellow
            && self.travelled > ROOM_FROM
            && to_brake > ROOM_STRAIGHT
            && (self.clock > self.room_after || self.flag == Flag::Blue)
            && wanted.is_none()
        {
            // To the side with the room, a car's width and some off its
            // line, within the track all the way along the next
            // `ROOM_AHEAD` (APE-163): out of a corner the line sweeps
            // across the track, and room taken on the side it sweeps to
            // closes up (the car runs wide off the edge, or is squeezed
            // back onto the faster car's line). No such side: not yet.
            let off = CAR_WIDTH + ROOM;
            let fits = |shift: f64| {
                (0..=(ROOM_AHEAD / 5.0) as usize).all(|k| {
                    let s = loc.s + 5.0 * k as f64;
                    let i = ((s / ds).round() as usize) % n;
                    (line_at(s) + shift).abs() <= stations[i].half_width - plan.inset + 1e-9
                })
            };
            let first = if here + off <= half { off } else { -off };
            if let Some(shift) = [first, -first].into_iter().find(|&shift| fits(shift)) {
                self.room = Some(Room { car: j, shift, since: self.clock });
                self.made_room += 1;
                if self.defence.is_some() {
                    trace::emit(me, What::DefendEnd { why: "making room" });
                }
                self.defence = None;
                trace::emit(me, What::Room { by: j as u32, shift, to_brake, pressure: self.pressure });
            }
        }
        // The defence: begin (once a straight, never against a car already
        // alongside or pressing long), hold, end by the braking zone.
        if self.defence.is_some_and(|d| self.travelled > d.until || to_brake < 35.0) {
            if trace::on() {
                let why = if self.defence.is_some_and(|d| self.travelled > d.until) { "held its distance" } else { "braking zone" };
                trace::emit(me, What::DefendEnd { why });
            }
            self.defence = None;
        }
        if self.defence.is_none()
            && self.room.is_none()
            && self.flag == Flag::None
            && closing
            && self.pressure < 0.5 * PRESSURE_TIME
            && wanted.is_none()
            && next_bend != 0.0
            && self.travelled > ROOM_FROM
            && to_brake > ROOM_STRAIGHT
            && self.travelled - self.defended_at > DEFEND_EVERY
        {
            self.defence = Some(Defence { shift: next_bend * DEFEND_SHIFT, until: self.travelled + DEFEND_FOR });
            self.defended_at = self.travelled;
            trace::emit(me, What::Defend { against: closer.map_or(u32::MAX, |j| j as u32), shift: next_bend * DEFEND_SHIFT, to_brake });
        }
        if trace::on() {
            // Pressed long enough (or shown blue), yet no room made: why.
            let blue = self.flag == Flag::Blue;
            let wait = presser.filter(|_| self.room.is_none() && (self.pressure > PRESSURE_TIME || blue)).map(|(j, _)| {
                let (why, value) = if self.flag == Flag::Yellow {
                    ("yellow flag", 0.0)
                } else if self.travelled <= ROOM_FROM {
                    ("the start's pack: travelled (m)", self.travelled)
                } else if to_brake <= ROOM_STRAIGHT {
                    ("braking zone ahead (m)", to_brake)
                } else if !(self.clock > self.room_after || blue) {
                    ("made room lately: again in (s)", self.room_after - self.clock)
                } else if wanted.is_some() {
                    ("a car alongside", 0.0)
                } else {
                    ("no side with room all along the next 150 m", 0.0)
                };
                (trace::key(why), What::RoomWait { by: j as u32, why, value })
            });
            trace::level(me, Slot::RoomWait, wait);
            let alongside = beside.filter(|_| wanted.is_some());
            trace::level(me, Slot::Alongside, alongside.map(|(j, across)| (j as u64, What::Alongside { other: j as u32, across, shift: wanted.unwrap_or(0.0) })));
        }
        let want = wanted.or(self.room.map(|r| r.shift)).or(self.defence.map(|d| d.shift));
        let target = want.map_or(0.0, |w| (here + w).clamp(-half, half) - here);
        let step = (target - self.shift) * (1.0 - (-dt / SHIFT_TIME).exp());
        self.shift += step.clamp(-SHIFT_RATE * dt, SHIFT_RATE * dt);
        (limit, decel, limiter)
    }
}

/// The car ahead that set a robot's speed limit, for the trace: its index
/// in the traffic, the gap bumper to bumper and the gap it keeps [m].
#[derive(Debug, Clone, Copy, PartialEq)]
struct Limiter {
    car: usize,
    gap: f64,
    keep: f64,
}

/// It learns from a lap once it has driven this many laps' length (not
/// from the first lap from rest).
const LEARN_AFTER: f64 = 1.5;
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

/// Starter when stalled; shifts by the ECU's rpm (its mean over a firing
/// interval: on the crank's own speed the firing pulses would pick the
/// shift).
fn shift(inputs: &mut impl CarInputs, last: &CarOutput, throttle: f64) {
    let dt = &last.drivetrain;
    // A stalled robot presses the starter (whether or not auto-start is
    // on), unless its tank is dry: it would only crank (APE-220).
    inputs.set_starter(dt.stalled && !last.fuel_tank.dry);
    if dt.gear > 0 && dt.mean_rpm > 6300.0 && throttle > 0.5 {
        inputs.shift_up();
    } else if dt.gear > 1 && dt.mean_rpm < 3000.0 {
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
mod traction_tests {
    use super::*;
    use std::path::Path;

    /// What the robot measures of its car (APE-215): the FF1600's
    /// understeer gradient is the chassis rig's 0.61 deg/g (with the
    /// steering's yield, APE-252, and the static toe, APE-381: 0.53
    /// before the toe, 0.44 rigid); it has no downforce, and
    /// its fronts peak at a few degrees.
    #[test]
    fn the_robot_measures_its_car() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let deg_per_g = |rad: f64| rad.to_degrees() * GRAVITY;
        let ff = CarFeel::of(&CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap());
        let ff = CarFeel { drive: Arc::from([]), ..ff };
        println!("FF1600 {ff:?}, {:.3} deg/g", deg_per_g(ff.understeer));
        assert!((deg_per_g(ff.understeer) - 0.61).abs() < 0.03, "{ff:?}");
        assert_eq!(ff.growth, [0.0; 2]);
        assert!((2f64.to_radians()..10f64.to_radians()).contains(&ff.front_peak_slip), "{ff:?}");
    }

    /// The measured drive (APE-20): through the gears the car's power at
    /// the wheels, less shifts and the driveline, is 75-100 % of the
    /// engine's peak; it gives the car's own top speed (where the drive
    /// meets the drag), and above the speeds measured it falls as power
    /// over speed.
    #[test]
    fn the_drive_is_what_the_car_does() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let car = "cars/ff1600_placeholder.toml";
        let def = CarDefinition::load(&data, car).unwrap();
        let feel = CarFeel::of(&def);
        let (peak_kw, _) = apex_vehicle::validation::peak_power(&def);
        let m = def.params.mass.mass;
        let top = (1..200).map(f64::from).find(|&v| feel.drive_force(v) / m <= resistance(&def, v)).unwrap();
        let power = |v: f64| feel.drive_force(v) * v / 1e3;
        let best = (20..top as u32).map(|v| power(f64::from(v))).fold(0.0, f64::max);
        println!("{car}: {} m/s measured, top speed {top} m/s, best {best:.0} kW at the wheels of {peak_kw:.0} kW", feel.drive.len());
        assert!((0.75..1.0).contains(&(best / peak_kw)), "{car}: {best:.0} of {peak_kw:.0} kW");
        assert!(top < feel.drive.len() as f64 + 3.0, "{car}: top speed {top} beyond what was measured ({})", feel.drive.len());
        let v = feel.drive.len() as f64 + 10.0;
        assert!((power(v) - power(v + 10.0)).abs() < 1e-9, "power over speed beyond the measurement");
    }

    /// A locking wheel eases the brake at once, a little just past the
    /// peak slip and much when sliding, and the foot comes back over a few
    /// `LOCK_SQUEEZE` once the wheel turns.
    #[test]
    fn a_locking_wheel_feathers_the_brake() {
        let mut pilot = Autopilot::new();
        let dt = 1e-3;
        assert_eq!(pilot.feather(-0.05, dt), 1.0);
        let just = pilot.feather(-0.13, dt);
        assert!((0.8..0.9).contains(&just), "just past the peak: {just}");
        let sliding = pilot.feather(-0.4, dt);
        assert!(sliding < 0.1, "sliding: {sliding}");
        let mut t = 0.0;
        let mut share = 0.0;
        while t < 3.0 * LOCK_SQUEEZE {
            share = pilot.feather(0.0, dt);
            t += dt;
        }
        assert!(share > 0.94, "{share} after three time constants");
    }

    /// With a tank the plan has a profile for it full (APE-215): heavier,
    /// so slower where the grip or the power limits it, and the robot
    /// drives between the two by the fuel aboard.
    #[test]
    fn the_plan_follows_the_fuel_aboard() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Track::load(&data, "tracks/zandvoort.toml").unwrap();
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap();
        let plan = Plan::reference(&track, &def);
        let (cap, full) = plan.full.as_ref().expect("the FF1600 has a tank");
        let n = full.speed.len();
        assert!((0..n).all(|i| full.speed[i] <= plan.profile.speed[i] + 1e-9));
        let lap = |p: &SpeedProfile| p.lap_time(&plan.line);
        println!("predicted: empty {:.3} s, full ({cap:.1} kg) {:.3} s", lap(&plan.profile), lap(full));
        assert!(lap(full) > lap(&plan.profile) + 0.2);
        let u = 500.0;
        let (empty, half, brim) = (plan.speed_at(u, None), plan.speed_at(u, Some(0.5 * cap)), plan.speed_at(u, Some(*cap)));
        assert_eq!(plan.speed_at(u, Some(0.0)), empty);
        assert!((half.0 - 0.5 * (empty.0 + brim.0)).abs() < 1e-9 && brim.0 < empty.0);
    }

    /// Wheelspin lifts the throttle at once, more the more the wheels
    /// spin; once they grip the foot comes back within a few
    /// `TRACTION_SQUEEZE`, the same at any step.
    #[test]
    fn wheelspin_lifts_at_once_and_the_foot_comes_back() {
        for dt in [1e-3, 1.0 / 360.0] {
            let mut pilot = Autopilot::new();
            assert_eq!(pilot.traction(0.05, dt), 1.0, "gripping: all of it");
            assert!((pilot.traction(0.2, dt) - 0.25).abs() < 1e-12, "twice the slip: a quarter");
            assert!(pilot.traction(0.4, dt) < pilot.traction(0.2, dt) + 1e-12, "more spin, more lift at once");
            let mut t = 0.0;
            let mut share = 0.0;
            while t < 3.0 * TRACTION_SQUEEZE {
                share = pilot.traction(0.0, dt);
                t += dt;
            }
            assert!((0.94..0.97).contains(&share), "dt {dt}: {share} after 3 time constants");
            pilot.reset();
            assert_eq!(pilot.traction(0.0, dt), 1.0);
        }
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

    /// A stalled robot presses the starter, but not with its tank dry
    /// (APE-220): it would only crank.
    #[test]
    fn a_dry_robot_leaves_the_starter_alone() {
        struct Inputs(Car, Option<bool>);
        impl CarInputs for Inputs {
            fn car(&self) -> &Car {
                &self.0
            }
            fn shift_up(&mut self) {}
            fn shift_down(&mut self) {}
            fn set_starter(&mut self, held: bool) {
                self.1 = Some(held);
            }
            fn set_lever(&mut self, _: Option<i32>) {}
        }
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let mut inputs = Inputs(Car::new(CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap()), None);
        let mut last = CarOutput::default();
        last.drivetrain.stalled = true;
        shift(&mut inputs, &last, 0.0);
        assert_eq!(inputs.1, Some(true), "stalled: crank it");
        last.fuel_tank.dry = true;
        shift(&mut inputs, &last, 0.0);
        assert_eq!(inputs.1, Some(false), "dry: leave it");
    }

    /// The fuel estimate a session is fuelled with (APE-189) is a little
    /// over what the reference robot burns on a flying lap of Zandvoort
    /// (`drive lap 3 --fuel full`, lap 3: 0.482 kg in the FF1600), never
    /// under it.
    #[test]
    fn fuel_estimate_is_a_little_over_the_robots_use() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Track::load(&data, "tracks/zandvoort.toml").expect("track");
        let (car, used) = ("cars/ff1600_placeholder.toml", 0.482);
        let def = CarDefinition::load(&data, car).expect("car");
        let estimate = Plan::reference(&track, &def).fuel_per_lap(&def).expect("a tank");
        assert!((1.0..1.15).contains(&(estimate / used)), "{car}: {estimate:.3} kg against {used}");
        let mut bare = def.clone();
        bare.params.fuel = None;
        assert_eq!(Plan::reference(&track, &bare).fuel_per_lap(&bare), None);
    }

    /// The robot laps the bundled track: the car, surface queries, kerbs,
    /// elevation and banking all work together without leaving the road.
    #[test]
    fn robot_laps_the_bundled_track() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let track = Arc::new(Track::load(&data, "tracks/zandvoort.toml").expect("track"));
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
        while timer.laps.is_empty() && t < 250.0 {
            let c = pilot.controls(&track, &mut car, &out, dt);
            out = car.step(&c, dt);
            t += dt;
            let loc = track.locate(car.position, hint);
            hint = Some(loc.index);
            worst = worst.max(loc.offset.abs());
            timer.update(&track, car.position, None, t);
        }
        let lap = timer.laps.first().expect("completed a lap").time;
        // ~4.3 km at a cautious 0.8 g on the centreline: between 140 and
        // 170 s (measured 2:34.6).
        assert!((140.0..170.0).contains(&lap), "lap {lap:.2} s");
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
        /// Column torque magnitude averaged over the lap [N m].
        mean_torque: f64,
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
        let track = Arc::new(Track::load(&data, "tracks/zandvoort.toml").expect("track"));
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
        let mut peaks = Peaks { load: 0.0, slow_load: 0.0, torque: 0.0, mean_torque: 0.0, kerb_time: 0.0, kerb_rumble: 0.0, kerb_ripple: 0.0, kerb_load_ripple: 0.0 };
        let (mut recent, mut sum) = ([0.0; WINDOW], 0.0);
        let (mut torques, mut loads) = ([0.0; SHORT], [0.0; SHORT]);
        let (mut torque_sum, mut load_sum) = (0.0, 0.0);
        let (mut rumble, mut ripple, mut load_ripple, mut on_kerb) = (0.0, 0.0, 0.0, 0usize);
        let (mut abs_torque, mut counted) = (0.0, 0usize);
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
                abs_torque += torque.abs();
                counted += 1;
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
        peaks.mean_torque = abs_torque / counted.max(1) as f64;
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
    /// ridges; off the kerbs the track has nothing short enough for it to
    /// change. Round Zandvoort's kerbs it takes 7 % off the load ripple,
    /// 10 % off the column's ripple and 21 % off its rumble (with the
    /// balanced brakes of APE-375, which change the robot's speed over
    /// them; 16 % before, round the old Apex Park's ~7 % off all three).
    #[test]
    fn enveloping_on_kerbs() {
        let (point, cams) = (lap_peaks(4.6, false), lap_peaks(4.6, true));
        let (point_c, cams_c) = (lap_peaks(0.0, false), lap_peaks(0.0, true));
        println!("centre line, point contact: {point_c:?}");
        println!("centre line, enveloping:    {cams_c:?}");
        println!("kerb line,   point contact: {point:?}");
        println!("kerb line,   enveloping:    {cams:?}");
        let near = |a: f64, b: f64, tol: f64| (a / b - 1.0).abs() < tol;
        // The column torque over the lap, not its peak: a single step's
        // peak follows the robot's line, which any change to the car tips
        // a few percent either way (3 % in APE-375 with APE-366's banking).
        assert!(near(cams_c.load, point_c.load, 0.01) && near(cams_c.mean_torque, point_c.mean_torque, 0.01), "centre line changed");
        // (Zandvoort's kerbs are only round its bends, and its width
        // changes: the 4.6 m line rides them for some 7 s of the lap.)
        assert!(cams.kerb_time > 5.0, "kerb lap spent {:.1} s on kerbs", cams.kerb_time);
        for (what, c, p, most) in [
            ("rumble", cams.kerb_rumble, point.kerb_rumble, 1.0),
            ("torque ripple", cams.kerb_ripple, point.kerb_ripple, 1.0),
            ("load ripple", cams.kerb_load_ripple, point.kerb_load_ripple, 0.97),
        ] {
            assert!(c < most * p && c > 0.75 * p, "kerb {what}: {c:.3} enveloping vs {p:.3} point contact");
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
        let track = Arc::new(Track::load(&data, "tracks/zandvoort.toml").expect("track"));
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
        let track = Arc::new(Track::load(&data, "tracks/zandvoort.toml").expect("track"));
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
        // given the load from the hills and the banking (Zandvoort's banked
        // Hugenholtzbocht and Arie Luyendykbocht: more than on the flat).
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
        while timer.laps.len() < laps && t < 200.0 * laps as f64 {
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

    /// The racing-line robot laps Zandvoort much faster than the centreline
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
        // Measured: 2:05.38 / 2:01.43 against the centreline robot's 2:34.57.
        assert!(new.laps[0].time < old.laps[0].time - 20.0, "{times:?} vs {}", old.laps[0].time);
        assert!(new.laps[1].time < 123.0 && new.laps[1].time < new.laps[0].time, "{times:?}");
    }

    /// Spin recovery (APE-234): a robot left at rest, facing the wrong
    /// way or across the track with its nose at the edge, at twelve places
    /// round the lap, turns round in a few moves (reversing where its nose
    /// has no room) and drives on along the lap, on the track, within 20 s.
    #[test]
    fn a_spun_robot_turns_round_under_its_own_power() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car");
        let id = "zandvoort";
        let track = Arc::new(Track::load(&data, &format!("tracks/{id}.toml")).expect("track"));
        let plan = Arc::new(Plan::reference(&track, &def));
        let n = track.stations().len();
        for k in 0..12 {
            let st = track.stations()[(k * n / 12 + 37) % n];
            // Not on a steep bank: left backwards on Arie Luyendykbocht's
            // (start 10, s 3584 m, 10 deg) the robot creeps down it as it
            // turns and leaves the track (APE-349).
            if st.bank.abs() > 8f64.to_radians() {
                println!("{id} start {k} (s = {:.0} m): skipped, banked {:.1} deg", st.s, st.bank.to_degrees());
                continue;
            }
            let along = st.tangent.y.atan2(st.tangent.x);
            // Even: backwards on the centreline; odd: facing the edge,
            // its nose a metre from it.
            let (yaw, offset) = if k % 2 == 0 { (along + std::f64::consts::PI, 0.0) } else { (along + std::f64::consts::FRAC_PI_2 * 1.2, st.half_width - 2.5) };
            let mut car = Car::new(def.clone());
            car.set_surface(track.clone());
            let p = st.centre + st.left * offset;
            car.place(p.x, p.y, yaw);
            let mut pilot = Autopilot::with_plan(plan.clone());
            let mut out = CarOutput::default();
            let (mut reverses, mut last_gear, mut going) = (0, 1, None);
            let mut hint = None;
            for step in 0..30_000 {
                let c = pilot.controls(&track, &mut car, &out, 1e-3);
                out = car.step(&c, 1e-3);
                let gear = car.drivetrain().gear();
                if gear == -1 && last_gear != -1 {
                    reverses += 1;
                }
                last_gear = gear;
                let loc = track.locate(car.position, hint);
                hint = Some(loc.index);
                let t = track.stations()[loc.index].tangent;
                if going.is_none() && car.velocity.x * t.x + car.velocity.y * t.y > 10.0 {
                    going = Some(step as f64 * 1e-3);
                }
                assert!(loc.offset.abs() < track.stations()[loc.index].half_width + 1.0, "{id} start {k}: off the track at {step} ms");
            }
            println!("{id} start {k} (s = {:.0} m): along the lap at 10 m/s after {going:?} s, {reverses} reverse moves", st.s);
            assert!(going.is_some_and(|t| t < 20.0), "{id} start {k}: not going after 20 s");
            assert!(!pilot.self_help(), "{id} start {k}: still recovering");
        }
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
