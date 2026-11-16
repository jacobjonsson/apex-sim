//! Handling validation: the standard proving-ground manoeuvres, measured the
//! same way every time, and checked against targets with tolerances.
//!
//! Every target says where its band comes from ([`Basis`]): the class
//! regulations, a published figure for a real car, or our own estimate.
//! An estimate is a plausibility band, not a measurement; see
//! `docs/VALIDATION.md` for the sources and for what could not be found.
//!
//! Used by `tools/chassis-rig` (prints the table) and by this module's tests
//! (fail the build when the bundled FF1600 drifts out of a band).

use crate::car::{Car, CarOutput, Controls};
use crate::params::CarDefinition;
use crate::GRAVITY;

/// Where a target's band comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Basis {
    /// Fixed by the class regulations.
    Regulation,
    /// Published for a real car (manufacturer or secondary listing).
    Published,
    /// Our estimate for the class: plausibility only, not measured.
    Estimate,
}

impl Basis {
    pub fn label(self) -> &'static str {
        match self {
            Basis::Regulation => "reg",
            Basis::Published => "pub",
            Basis::Estimate => "est",
        }
    }
}

/// A measured quantity and the band it must fall in.
#[derive(Debug, Clone, Copy)]
pub struct Target {
    pub key: Metric,
    pub name: &'static str,
    pub unit: &'static str,
    pub min: f64,
    pub max: f64,
    pub basis: Basis,
    /// Short citation; full references in docs/VALIDATION.md.
    pub source: &'static str,
}

/// What a target measures.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Metric {
    Mass,
    PeakPower,
    ZeroTo100,
    MaxLateral,
    UndersteerGradient,
    StepSteerRise,
    StepSteerOvershoot,
    BrakingDistance100,
    MeanBrakingDecel,
}

/// Validation targets for the Formula Ford 1600 (Kent).
pub const FF1600_TARGETS: &[Target] = &[
    Target {
        key: Metric::Mass,
        name: "mass with driver",
        unit: "kg",
        min: 500.0,
        max: 510.0,
        basis: Basis::Regulation,
        source: "Ford FF1600 Kent tech regs 2023 / BRSCC 2023 5.14: min 500 kg with driver",
    },
    Target {
        key: Metric::PeakPower,
        name: "peak engine power",
        unit: "kW",
        min: 75.0,
        max: 87.0,
        basis: Basis::Published,
        source: "Ford: Kent 105 PS (77 kW); listings 110-116 hp (82-87 kW)",
    },
    Target {
        key: Metric::ZeroTo100,
        name: "0-100 km/h",
        unit: "s",
        min: 4.8,
        max: 6.5,
        basis: Basis::Published,
        source: "secondary listings: ~6.0 s 0-100 km/h, ~5 s 0-60 mph (low confidence)",
    },
    Target {
        key: Metric::MaxLateral,
        name: "max steady lateral (ramp steer, 72 km/h)",
        unit: "g",
        min: 1.2,
        max: 1.5,
        basis: Basis::Estimate,
        source: "no aero; treaded cross-ply mu ~1.3-1.45 (no published FF1600 skidpad found)",
    },
    Target {
        key: Metric::UndersteerGradient,
        name: "understeer gradient (0.1-0.4 g)",
        unit: "deg/g",
        min: 0.0,
        max: 1.5,
        basis: Basis::Estimate,
        source: "mild understeer, a stable club setup",
    },
    Target {
        key: Metric::StepSteerRise,
        name: "step steer yaw rate 90% rise (90 km/h)",
        unit: "ms",
        min: 40.0,
        max: 150.0,
        basis: Basis::Estimate,
        source: "light single-seater, short relaxation lengths",
    },
    Target {
        key: Metric::StepSteerOvershoot,
        name: "step steer yaw rate overshoot",
        unit: "%",
        min: 0.0,
        max: 30.0,
        basis: Basis::Estimate,
        source: "well-damped yaw mode",
    },
    Target {
        key: Metric::BrakingDistance100,
        name: "100-0 km/h, full pedal",
        unit: "m",
        min: 26.0,
        max: 36.0,
        basis: Basis::Estimate,
        source: "v^2 / (2 mu g) with mu 1.1-1.5 (fronts may lock at full pedal)",
    },
    Target {
        key: Metric::MeanBrakingDecel,
        name: "mean decel 90-20 km/h, full pedal",
        unit: "g",
        min: 1.1,
        max: 1.55,
        basis: Basis::Estimate,
        source: "tire mu, no downforce",
    },
];

const DT: f64 = 1e-3;

/// Results of the standard manoeuvres.
#[derive(Debug, Clone, Default)]
pub struct Measurements {
    pub mass: f64,
    /// [kW] and where [rpm].
    pub peak_power: f64,
    pub peak_power_rpm: f64,
    /// 0-100 km/h [s], full throttle, automatic clutch, upshift at 6500 rpm.
    pub zero_to_100: f64,
    /// Ramp steer at 20 m/s.
    pub ramp: RampSteer,
    /// 3 deg road-wheel step at 25 m/s.
    pub step: StepSteer,
    /// Full pedal from 100 km/h.
    pub braking: Braking,
}

impl Measurements {
    pub fn value(&self, m: Metric) -> f64 {
        match m {
            Metric::Mass => self.mass,
            Metric::PeakPower => self.peak_power,
            Metric::ZeroTo100 => self.zero_to_100,
            Metric::MaxLateral => self.ramp.max_ay,
            Metric::UndersteerGradient => self.ramp.understeer_gradient,
            Metric::StepSteerRise => self.step.rise * 1e3,
            Metric::StepSteerOvershoot => self.step.overshoot * 100.0,
            Metric::BrakingDistance100 => self.braking.distance,
            Metric::MeanBrakingDecel => self.braking.mean_decel,
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct RampSteer {
    /// Peak lateral acceleration [g].
    pub max_ay: f64,
    /// Road-wheel steer above the kinematic angle per g, from 0.1-0.4 g [deg/g].
    pub understeer_gradient: f64,
    /// Steering-wheel torque at 0.5 g and 1.0 g [N m] (magnitude), and its peak
    /// with the lateral acceleration there [g].
    pub torque_at_half_g: f64,
    pub torque_at_1g: f64,
    pub torque_peak: f64,
    pub torque_peak_ay: f64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct StepSteer {
    /// Steady yaw rate [deg/s] and the neutral-steer value [deg/s].
    pub yaw_rate: f64,
    pub neutral_yaw_rate: f64,
    /// Time from the step to 90 % of the steady yaw rate [s].
    pub rise: f64,
    /// Peak over steady, minus one.
    pub overshoot: f64,
    /// Steady steering-wheel torque [N m] (magnitude).
    pub torque: f64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Braking {
    /// Stopping distance [m] and time [s].
    pub distance: f64,
    pub time: f64,
    /// Mean deceleration between 90 and 20 km/h [g].
    pub mean_decel: f64,
}

/// Speed-holding throttle/brake.
fn hold_speed(car: &Car, target: f64) -> (f64, f64) {
    let err = target - car.body_velocity().x;
    ((0.5 * err).clamp(0.0, 1.0), (-0.5 * err).clamp(0.0, 1.0))
}

/// Peak full-throttle engine power [kW] and its rpm, up to the rev limiter.
pub fn peak_power(def: &CarDefinition) -> (f64, f64) {
    let p = def.params.drivetrain();
    (100..=(p.engine.rev_limit_rpm / 10.0) as u32)
        .map(|r| r * 10)
        .map(|rpm| {
            let rpm = rpm as f64;
            (p.full_throttle_torque(rpm) * rpm * std::f64::consts::TAU / 60.0 / 1e3, rpm)
        })
        .fold((0.0, 0.0), |best, x| if x.0 > best.0 { x } else { best })
}

/// Standing start, full throttle, automatic clutch, upshifts at `shift_rpm`:
/// time to `kmh` [s] (NaN if not reached in 30 s).
pub fn acceleration(def: &CarDefinition, kmh: f64, shift_rpm: f64) -> f64 {
    let mut car = Car::new(def.clone());
    let mut t = 0.0;
    while t < 30.0 {
        let out = car.step(&Controls { throttle: 1.0, ..Default::default() }, DT);
        if out.drivetrain.rpm > shift_rpm {
            car.shift_up();
        }
        t += DT;
        if car.body_velocity().x * 3.6 >= kmh {
            return t;
        }
    }
    f64::NAN
}

/// Slow steering ramp (8 deg/s at the wheel) at 20 m/s until the car is past
/// the limit.
pub fn ramp_steer(def: &CarDefinition) -> RampSteer {
    ramp_steer_with(Car::new(def.clone()))
}

/// [`ramp_steer`] with a prepared car (e.g. tires at another temperature).
pub fn ramp_steer_with(mut car: Car) -> RampSteer {
    const SPEED: f64 = 20.0;
    const RATE: f64 = 8.0; // deg/s, steering wheel
    let def = car.definition().clone();
    let p = &def.params;
    car.set_speed(SPEED);
    let kin = |ay_g: f64| (p.geometry.wheelbase * ay_g * GRAVITY / (SPEED * SPEED)).to_degrees();
    let mut r = RampSteer::default();
    let (mut lin, mut half, mut one) = (Vec::new(), None, None);
    let mut t = 0.0;
    while t < 20.0 && car.body_velocity().y.abs() < 5.0 {
        let sw = (RATE * t).to_radians();
        let (throttle, brake) = hold_speed(&car, SPEED);
        let out = car.step(&Controls { steering_wheel_angle: sw, throttle, brake, clutch: None }, DT);
        let ay = out.acceleration.y / GRAVITY;
        let tq = -out.steering_torque; // restoring torque is negative in a left turn
        if ay > r.max_ay {
            r.max_ay = ay;
        }
        if tq > r.torque_peak {
            r.torque_peak = tq;
            r.torque_peak_ay = ay;
        }
        if (0.1..0.4).contains(&ay) {
            lin.push((ay, sw.to_degrees() / p.steering.ratio - kin(ay)));
        }
        if half.is_none() && ay >= 0.5 {
            half = Some(tq);
        }
        if one.is_none() && ay >= 1.0 {
            one = Some(tq);
        }
        t += DT;
    }
    r.understeer_gradient = match (lin.first(), lin.last()) {
        (Some(a), Some(b)) if b.0 > a.0 + 0.1 => (b.1 - a.1) / (b.0 - a.0),
        _ => f64::NAN,
    };
    r.torque_at_half_g = half.unwrap_or(f64::NAN);
    r.torque_at_1g = one.unwrap_or(f64::NAN);
    r
}

/// 3 deg road-wheel step steer at 25 m/s.
pub fn step_steer(def: &CarDefinition) -> StepSteer {
    const SPEED: f64 = 25.0;
    const STEP_AT: f64 = 1.0;
    let road = 3.0_f64.to_radians();
    let p = &def.params;
    let mut car = Car::new(def.clone());
    car.set_speed(SPEED);
    let mut trace = Vec::new();
    let mut out = CarOutput::default();
    let mut t = 0.0;
    while t < 5.0 {
        let (throttle, brake) = hold_speed(&car, SPEED);
        let sw = if t >= STEP_AT { road * p.steering.ratio } else { 0.0 };
        out = car.step(&Controls { steering_wheel_angle: sw, throttle, brake, clutch: None }, DT);
        if t >= STEP_AT {
            trace.push((t - STEP_AT, car.angular_velocity.z.to_degrees()));
        }
        t += DT;
    }
    let steady = trace.last().map_or(f64::NAN, |x| x.1);
    let peak = trace.iter().map(|x| x.1).fold(f64::MIN, f64::max);
    StepSteer {
        yaw_rate: steady,
        neutral_yaw_rate: (SPEED * road / p.geometry.wheelbase).to_degrees(),
        rise: trace.iter().find(|x| x.1 >= 0.9 * steady).map_or(f64::NAN, |x| x.0),
        overshoot: peak / steady - 1.0,
        torque: out.steering_torque.abs(),
    }
}

/// Full pedal from `kmh` to a stop.
pub fn braking(def: &CarDefinition, kmh: f64) -> Braking {
    braking_with(Car::new(def.clone()), kmh)
}

/// [`braking`] with a prepared car.
pub fn braking_with(mut car: Car, kmh: f64) -> Braking {
    car.set_speed(kmh / 3.6);
    let (mut b, mut t90, mut t20) = (Braking::default(), None, None);
    while car.body_velocity().x > 0.05 && b.time < 10.0 {
        car.step(&Controls { brake: 1.0, ..Default::default() }, DT);
        let v = car.body_velocity().x;
        b.distance += v * DT;
        b.time += DT;
        if t90.is_none() && v * 3.6 <= 90.0 {
            t90 = Some(b.time);
        }
        if t20.is_none() && v * 3.6 <= 20.0 {
            t20 = Some(b.time);
        }
    }
    b.mean_decel = match (t90, t20) {
        (Some(a), Some(z)) => (70.0 / 3.6) / (z - a) / GRAVITY,
        _ => f64::NAN,
    };
    b
}

/// Repeated hard stops (APE-188): how a car's brakes heat, settle and fade.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FadeTest {
    /// Each stop starts here [m/s] and ends at [`FADE_STOP_SPEED`].
    pub speed: f64,
    /// Brake pedal, held through each stop (no modulation, so the stop
    /// follows the pads' friction) [0..=1].
    pub pedal: f64,
    /// Time at `speed` before each stop, cooling [s].
    pub cruise: f64,
    pub stops: usize,
}

/// A stop ends below this [m/s].
pub const FADE_STOP_SPEED: f64 = 1.0;

impl FadeTest {
    /// The standard test for `def`: from 80 % of its top speed on the
    /// limiter, with the pedal where the brakes give 1 g of torque at their
    /// window's friction (`m g r / max_torque`: below the tires' limit, so
    /// no wheel locks and the stop is the brakes'), 5 s at that speed
    /// between stops (a fade test: far less cooling than a lap gives), 20
    /// stops.
    pub fn standard(def: &CarDefinition) -> Self {
        let p = &def.params;
        let radius = |front: bool| if front { &def.front_tire } else { &def.rear_tire }.loaded_radius(def.static_load(front));
        let g = &p.gearbox;
        let top_ratio = g.ratios.last().copied().unwrap_or(1.0) * g.final_drive;
        let top = p.engine.rev_limit_rpm * std::f64::consts::TAU / 60.0 / top_ratio * radius(false);
        let pedal = p.mass.mass * GRAVITY * 0.5 * (radius(true) + radius(false)) / p.brakes.max_torque();
        Self { speed: 0.8 * top, pedal: pedal.min(1.0), cruise: 5.0, stops: 20 }
    }
}

/// One stop of a [`FadeTest`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Stop {
    /// Stopping distance [m] and time [s] from `speed` to
    /// [`FADE_STOP_SPEED`], and the mean deceleration [g].
    pub distance: f64,
    pub time: f64,
    pub mean_decel: f64,
    /// Front-left disc as the stop began and its hottest [K]; the hottest
    /// front-left pad and rear-left disc [K] (0 for brakes without
    /// temperatures).
    pub disc_start: f64,
    pub disc_peak: f64,
    pub pad_peak: f64,
    pub rear_disc_peak: f64,
    /// Lowest front pad friction relative to the window's [-].
    pub friction: f64,
    /// The hottest front-left caliper over the stop and the cruise after
    /// it [K], the most vapour in it [m^3], and the longest front pedal
    /// travel in the stop [share of the stroke] (APE-222).
    pub caliper_peak: f64,
    pub vapour_peak: f64,
    pub travel_peak: f64,
}

/// Runs `test` on `car` as given (its brakes as set: `Car::new` warm, or
/// at ambient), calling `each` after every step with the time, the car,
/// its controls and output (for a log). Straight line on its surface.
pub fn repeated_stops(car: Car, test: &FadeTest, each: impl FnMut(f64, &Car, &Controls, &CarOutput)) -> Vec<Stop> {
    repeated_stops_car(car, test, each).0
}

/// [`repeated_stops`], and the car as the last stop ends.
pub fn repeated_stops_car(mut car: Car, test: &FadeTest, mut each: impl FnMut(f64, &Car, &Controls, &CarOutput)) -> (Vec<Stop>, Car) {
    let mut t = 0.0;
    let mut stops: Vec<Stop> = Vec::with_capacity(test.stops);
    let disc = |car: &Car, i: usize| car.brake_temperatures().map_or((0.0, 0.0), |b| (b[i].disc, b[i].pad));
    for _ in 0..test.stops {
        car.set_speed(test.speed);
        let cruise_end = t + test.cruise;
        while t < cruise_end {
            let (throttle, brake) = hold_speed(&car, test.speed);
            let c = Controls { throttle, brake, ..Default::default() };
            let out = car.step(&c, DT);
            t += DT;
            // The calipers heat on after the stop that heated the pads.
            if let (Some(s), Some(b)) = (stops.last_mut(), car.brake_temperatures()) {
                s.caliper_peak = s.caliper_peak.max(b[0].caliper);
                s.vapour_peak = s.vapour_peak.max(b[0].vapour);
            }
            each(t, &car, &c, &out);
        }
        let mut s = Stop { disc_start: disc(&car, 0).0, friction: f64::INFINITY, ..Stop::default() };
        let v0 = car.body_velocity().x;
        let c = Controls { brake: test.pedal, ..Default::default() };
        while car.body_velocity().x > FADE_STOP_SPEED && s.time < 60.0 {
            let out = car.step(&c, DT);
            t += DT;
            s.time += DT;
            s.distance += car.body_velocity().x * DT;
            let (d, pad) = disc(&car, 0);
            s.disc_peak = s.disc_peak.max(d);
            s.pad_peak = s.pad_peak.max(pad);
            s.rear_disc_peak = s.rear_disc_peak.max(disc(&car, 2).0);
            s.friction = s.friction.min(out.corners[0].brake.friction);
            s.travel_peak = s.travel_peak.max(out.corners[0].brake.pedal_travel);
            if let Some(b) = car.brake_temperatures() {
                s.caliper_peak = s.caliper_peak.max(b[0].caliper);
                s.vapour_peak = s.vapour_peak.max(b[0].vapour);
            }
            each(t, &car, &c, &out);
        }
        s.mean_decel = (v0 - FADE_STOP_SPEED) / s.time / GRAVITY;
        stops.push(s);
    }
    (stops, car)
}

/// Runs every manoeuvre.
pub fn measure(def: &CarDefinition) -> Measurements {
    let (peak_power, peak_power_rpm) = peak_power(def);
    Measurements {
        mass: def.params.mass.mass,
        peak_power,
        peak_power_rpm,
        zero_to_100: acceleration(def, 100.0, 6500.0),
        ramp: ramp_steer(def),
        step: step_steer(def),
        braking: braking(def, 100.0),
    }
}

/// Each target with its measured value and whether it passes.
pub fn check<'a>(targets: &'a [Target], m: &Measurements) -> Vec<(&'a Target, f64, bool)> {
    targets
        .iter()
        .map(|t| {
            let v = m.value(t.key);
            (t, v, (t.min..=t.max).contains(&v))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    fn ff1600() -> CarDefinition {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car data")
    }

    #[test]
    fn ff1600_meets_every_validation_target() {
        let m = measure(&ff1600());
        let failed: Vec<String> = check(FF1600_TARGETS, &m)
            .into_iter()
            .filter(|(_, _, ok)| !ok)
            .map(|(t, v, _)| format!("{} = {v:.3} {} not in [{}, {}] ({})", t.name, t.unit, t.min, t.max, t.source))
            .collect();
        assert!(failed.is_empty(), "{failed:#?}\n{m:#?}");
    }

    #[test]
    fn steering_torque_builds_then_lightens_before_the_grip_limit() {
        let r = ramp_steer(&ff1600());
        assert!(r.torque_at_1g > r.torque_at_half_g, "{r:?}");
        assert!(r.torque_peak_ay < r.max_ay - 0.05, "torque must peak before grip does: {r:?}");
    }

    #[test]
    fn braking_distance_agrees_with_the_mean_deceleration() {
        // v^2 / (2 a) from the measured mean deceleration, within the
        // ramp-in and the last few km/h.
        let b = braking(&ff1600(), 100.0);
        let ideal = (100.0_f64 / 3.6).powi(2) / (2.0 * b.mean_decel * GRAVITY);
        assert!((b.distance / ideal - 1.0).abs() < 0.12, "{b:?} vs {ideal:.1} m");
    }

    /// On the brush (APE-167) the FF1600 corners like it does on the MF it
    /// is fitted to: ramp-steer grip limit 1.372 vs 1.322 g isothermally
    /// (1.362 vs 1.320 g with the temperatures). The excess is the friction
    /// law's deliberate load sensitivity (APE-168): mu falls ~11 % per
    /// doubling of load against this MF's ~3 - 6 %, so tires below the
    /// nominal load grip more (a corner carries ~1.4 kN static against 1.5 /
    /// 2 kN nominal front / rear; on constant mu with the base's shape modes,
    /// APE-195, it is 1.320 g). Understeer 0.33 vs 0.36 deg/g. It brakes a
    /// little harder (1.23 vs 1.17 g isothermally, 1.18 vs 1.13 g with the
    /// temperatures): the flash heating takes its sliding friction down past
    /// the peak like the MF's (APE-207; it was 1.43 g when the law hardly
    /// fell with sliding speed). Its steering is lighter (6.1 vs 8.7 N m at
    /// 1 g): the brush's trail is 19 mm, the MF's 27 mm.
    #[test]
    fn the_ff1600_on_brush_tires_corners_like_on_the_magic_formula() {
        let def = ff1600();
        let car = |model| {
            let mut c = Car::new(def.clone());
            c.set_tire_model(model).unwrap();
            c.set_thermal_grip(false);
            c
        };
        let (mf, brush) = (ramp_steer_with(car(crate::TireModel::MagicFormula)), ramp_steer_with(car(crate::TireModel::Brush)));
        assert!((brush.max_ay / mf.max_ay - 1.0).abs() < 0.04, "brush {brush:?} vs MF {mf:?}");
        assert!((brush.understeer_gradient - mf.understeer_gradient).abs() < 0.2, "brush {brush:?} vs MF {mf:?}");
        let b = braking_with(car(crate::TireModel::Brush), 100.0);
        let bm = braking_with(car(crate::TireModel::MagicFormula), 100.0);
        assert!(b.mean_decel > bm.mean_decel, "{b:?}");
        // A placed car keeps its tire model.
        let mut c = car(crate::TireModel::Brush);
        c.place(1.0, 2.0, 0.5);
        assert_eq!(c.tire_model(), crate::TireModel::Brush);
    }

    #[test]
    fn a_heavier_car_fails_the_mass_target() {
        let mut def = ff1600();
        def.params.mass.mass = 560.0;
        let m = Measurements { mass: def.params.mass.mass, ..Default::default() };
        let mass = check(FF1600_TARGETS, &m).into_iter().find(|(t, _, _)| t.key == Metric::Mass).unwrap();
        assert!(!mass.2);
    }

    /// APE-188's rig scenario on the FF1600, from ambient: the first stops
    /// are long (cold pads), those in the window the shortest at the 1 g
    /// the pedal is set for, then the discs climb into fade and settle
    /// there, the stops growing again.
    #[test]
    fn repeated_stops_bite_cold_settle_and_fade() {
        let def = ff1600();
        let test = FadeTest::standard(&def);
        let mut car = Car::new(def.clone());
        car.set_brake_temperatures(apex_tire::Ambient::default().air);
        let stops = repeated_stops(car, &test, |_, _, _, _| {});
        let best = stops.iter().copied().min_by(|a, b| a.distance.total_cmp(&b.distance)).unwrap();
        let (first, last) = (stops[0], stops[stops.len() - 1]);
        assert!((best.friction - 1.0).abs() < 1e-9 && (best.mean_decel - 1.0).abs() < 0.03, "{best:?}");
        assert!(first.distance > 1.08 * best.distance && first.friction < 0.85, "{first:?} vs {best:?}");
        assert!(last.distance > 1.08 * best.distance && last.friction < 0.8, "{last:?} vs {best:?}");
        for w in stops.windows(2) {
            assert!(w[1].disc_peak > w[0].disc_peak, "{stops:#?}");
        }
        assert!(last.disc_peak - stops[stops.len() - 2].disc_peak < 5.0, "not settled: {stops:#?}");
    }

    /// APE-222 on the same test: fresh dry fluid and new pads hold (the
    /// calipers well under boiling, the pedal at its sound travel); fluid
    /// that has taken up water with pads worn to 2 mm boils: the pedal
    /// goes long, then to the floor and the stops grow, and it comes back
    /// as the calipers cool. The pads wear most in the hottest stops.
    #[test]
    fn repeated_stops_boil_wet_fluid_through_worn_pads() {
        let def = ff1600();
        let test = FadeTest::standard(&def);
        let mut car = Car::new(def.clone());
        car.set_brake_temperatures(apex_tire::Ambient::default().air);
        let new_pads = car.pad_thickness().unwrap();
        let (dry, after) = repeated_stops_car(car, &test, |_, _, _, _| {});
        let boiling = def.params.brakes.boiling_point().unwrap();
        let sound = dry[0].travel_peak;
        assert!(sound > 0.2 && sound < 0.3, "{sound}");
        for s in &dry {
            assert!(s.caliper_peak < boiling - 50.0 && s.vapour_peak == 0.0 && s.travel_peak == sound, "{s:?}");
        }
        let worn = after.pad_thickness().unwrap();
        assert!(worn[0] < new_pads[0] - 0.2e-3 && worn[0] > new_pads[0] - 2e-3, "{worn:?}");
        assert!(new_pads[0] - worn[0] > 2.0 * (new_pads[2] - worn[2]), "the fronts work harder: {worn:?}");

        let mut wet_def = def.clone();
        wet_def.params.brakes.fluid.as_mut().unwrap().water_percent = crate::brakes::WET_WATER_PERCENT;
        let mut car = Car::new(wet_def);
        car.set_brake_temperatures(apex_tire::Ambient::default().air);
        car.set_pad_thickness(Some([2e-3; 4]));
        let wet = repeated_stops(car, &test, |_, _, _, _| {});
        let first_boil = wet.iter().position(|s| s.vapour_peak > 0.0).expect("never boiled");
        assert!((8..18).contains(&first_boil), "boiled at stop {}: {wet:#?}", first_boil + 1);
        let floored = wet.iter().position(|s| s.travel_peak == 1.0).expect("never on the floor");
        assert!(floored >= first_boil, "{wet:#?}");
        let worst = wet.iter().map(|s| s.distance).fold(0.0, f64::max);
        assert!(worst > 1.8 * dry[floored].distance, "{worst} vs {}", dry[floored].distance);
        assert!(wet.last().unwrap().distance < 0.5 * worst, "it comes back as the fluid condenses: {wet:#?}");
    }
}
