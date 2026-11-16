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
//!
//! The FF1600 driven through its front wheels or all four
//! ([`layout_variant`], built in code; APE-209) is checked against targets
//! of its own ([`FWD_TARGETS`], [`AWD_TARGETS`], APE-218): 0-100 km/h, the
//! change of understeer on power and the torque steer at the rim. No real
//! car is behind them, so every band is our estimate. The real front-drive
//! car is the VW Golf VII GTI Performance ([`GOLF_GTI_TARGETS`], APE-250),
//! checked against published road tests where they exist. [`car_targets`]
//! finds a car file's targets.

use crate::car::{Car, CarOutput, Controls};
use crate::drivetrain::{CentreDiffParams, DriveLayout};
use crate::params::{CarDefinition, CvJointParams};
use crate::GRAVITY;
use apex_core::math::Vec3;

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
    /// Understeer gradient driving 0.25 g less with the speed held [deg/g].
    OnPowerUndersteer,
    /// Mean steering-wheel torque holding the wheel straight, full
    /// throttle 0-100 km/h, magnitude [N m].
    TorqueSteer,
    /// 0-100 km/h with the throttle held at the driven tires' peak slip
    /// ([`launched_acceleration`]): what a driver, or traction control,
    /// does in a magazine's launch [s].
    ZeroTo100Launched,
    /// 100-0 km/h at the constant pedal that stops shortest
    /// ([`threshold_braking`]): a stand-in for the ABS a road car's
    /// published stops are made with [m].
    ThresholdBraking100,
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

/// Validation targets for the VW Golf VII GTI Performance
/// (`data/cars/golf_gti_mk7.toml`, APE-250): the published figures from
/// road tests (sources G1-G6 in docs/VALIDATION.md), and estimates where
/// none exist. The stop and the launch are made as the magazines made
/// them, at full pedal and full throttle, through the car's ABS and
/// traction control (APE-264).
pub const GOLF_GTI_TARGETS: &[Target] = &[
    Target {
        key: Metric::Mass,
        name: "mass with driver, tank empty",
        unit: "kg",
        min: 1400.0,
        max: 1470.0,
        basis: Basis::Published,
        source: "C&D: 1413 kg with a full tank (2017 GTI Sport manual) less 37 kg of fuel, plus a 75 kg driver; VW EU kerb 1302-1351 kg",
    },
    Target {
        key: Metric::PeakPower,
        name: "peak engine power",
        unit: "kW",
        min: 165.0,
        max: 173.0,
        basis: Basis::Published,
        source: "VW: 169 kW (230 PS) at 4700-6200 rpm",
    },
    Target {
        key: Metric::ZeroTo100,
        name: "0-100 km/h, full throttle (traction control)",
        unit: "s",
        min: 5.9,
        max: 7.0,
        basis: Basis::Published,
        source: "AMS 04/2013 measured 6.2 s (manual, S001 18 in); VW 6.4 s; C&D 0-60 mph 5.9 s (2017 GTI Sport manual)",
    },
    Target {
        key: Metric::MaxLateral,
        name: "max steady lateral (ramp steer, 72 km/h)",
        unit: "g",
        min: 0.88,
        max: 1.00,
        basis: Basis::Published,
        source: "C&D 300 ft skidpad (~20 m/s, as the ramp): 0.93 g (2015 GTI), 0.94 g (2017 GTI Sport)",
    },
    Target {
        key: Metric::UndersteerGradient,
        name: "understeer gradient (0.1-0.4 g)",
        unit: "deg/g",
        min: 0.5,
        max: 3.0,
        basis: Basis::Estimate,
        source: "a road car set up to understeer, ~1-3 deg/g (none published for the GTI)",
    },
    Target {
        key: Metric::StepSteerRise,
        name: "step steer yaw rate 90% rise (90 km/h)",
        unit: "ms",
        min: 80.0,
        max: 250.0,
        basis: Basis::Estimate,
        source: "a heavier car on road tires: slower than the FF1600",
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
        name: "100-0 km/h, full pedal (ABS)",
        unit: "m",
        min: 33.0,
        max: 39.0,
        basis: Basis::Published,
        source: "AMS 04/2013 35.3 m (S001 18 in); C&D 70-0 mph 154-156 ft (47 m: ~37.5 m from 100 km/h)",
    },
    Target {
        key: Metric::OnPowerUndersteer,
        name: "understeer change driving 0.25 g (ramp, 20 m/s)",
        unit: "deg/g",
        min: 0.2,
        max: 2.0,
        basis: Basis::Estimate,
        source: "the driven fronts spend grip on drive: understeer grows on power (none published)",
    },
    Target {
        key: Metric::TorqueSteer,
        name: "torque steer at the rim (full throttle 0-100)",
        unit: "N m",
        min: 0.3,
        max: 4.0,
        basis: Basis::Estimate,
        source: "T tan(beta/2) on 0.44 / 0.73 m shafts, the driver's share after the power steering (APE-265); no logged trace found",
    },
];

/// The targets of a car file (relative to data/), if it has any: the
/// FF1600's and the Golf GTI's.
pub fn car_targets(file: &str) -> Option<&'static [Target]> {
    match file.replace('\\', "/").as_str() {
        "cars/ff1600_placeholder.toml" => Some(FF1600_TARGETS),
        "cars/golf_gti_mk7.toml" => Some(GOLF_GTI_TARGETS),
        _ => None,
    }
}

/// The FF1600 driven through its front wheels ([`layout_variant`]): no
/// real car, so every band is an estimate.
pub const FWD_TARGETS: &[Target] = &[
    Target {
        key: Metric::ZeroTo100,
        name: "0-100 km/h",
        unit: "s",
        min: 6.5,
        max: 10.5,
        basis: Basis::Estimate,
        source: "traction-limited: mu g Wf / (1 + mu h / L) ~ 0.45 g on 40 % front weight, then spin and shifts",
    },
    Target {
        key: Metric::OnPowerUndersteer,
        name: "understeer change driving 0.25 g (ramp, 20 m/s)",
        unit: "deg/g",
        min: 0.05,
        max: 0.8,
        basis: Basis::Estimate,
        source: "the driven fronts spend grip on drive: understeer grows on power",
    },
    Target {
        key: Metric::TorqueSteer,
        name: "torque steer at the rim (full throttle 0-100)",
        unit: "N m",
        min: 0.2,
        max: 3.0,
        basis: Basis::Estimate,
        source: "T tan(beta/2) left less right at the traction limit (~300 N m a wheel, 3-6 deg) through the steering gear; felt, held one-handed",
    },
];

/// The FF1600 driven through all four wheels ([`layout_variant`]): no real
/// car, so every band is an estimate.
pub const AWD_TARGETS: &[Target] = &[
    Target {
        key: Metric::ZeroTo100,
        name: "0-100 km/h",
        unit: "s",
        min: 4.4,
        max: 6.5,
        basis: Basis::Estimate,
        source: "power-limited past the first metres: the RWD car's band, a little quicker off the line",
    },
    Target {
        key: Metric::OnPowerUndersteer,
        name: "understeer change driving 0.25 g (ramp, 20 m/s)",
        unit: "deg/g",
        min: 0.0,
        max: 0.8,
        basis: Basis::Estimate,
        source: "40 % of the drive on the fronts: understeer grows on power",
    },
    Target {
        key: Metric::TorqueSteer,
        name: "torque steer at the rim (full throttle 0-100)",
        unit: "N m",
        min: 0.05,
        max: 2.0,
        basis: Basis::Estimate,
        source: "the FWD band scaled by the front's ~40 % share of the drive",
    },
];

/// The targets for the FF1600 driving `layout`'s wheels (its own as built
/// for rear drive).
pub fn targets(layout: DriveLayout) -> &'static [Target] {
    match layout {
        DriveLayout::Rear => FF1600_TARGETS,
        DriveLayout::Front => FWD_TARGETS,
        DriveLayout::All => AWD_TARGETS,
    }
}

/// The front half-shafts of a transverse engine whose differential sits
/// to the left (APE-75's lengths): 0.40 m left, 0.70 m right [m].
pub const TRANSVERSE_SHAFTS: [f64; 2] = [0.40, 0.70];

/// The inner joints this far above the wheel centres [m] (the shafts climb
/// to the differential: 5.7 deg short, 3.3 deg long at ride height), the
/// outer ones this far inboard of them [m].
const SHAFT_RISE: f64 = 0.04;
const OUTER_INBOARD: f64 = 0.03;

/// `def` driving `layout`'s wheels, built in code (APE-209, APE-218).
/// Front drive: its `[lsd]` on the front axle. All-wheel drive: a
/// clutch-pack centre differential, 40 % to the front (preload 50 N m,
/// ramps 0.3 on power / 0.1 on the overrun), its `[lsd]` at the rear, an
/// open front, the front final drive matched to the tire sizes. A driven
/// front runs on a transverse engine's unequal half-shafts
/// ([`TRANSVERSE_SHAFTS`], through CV joints, [`with_half_shafts`]).
/// `def`'s own layout: `def` unchanged.
pub fn layout_variant(def: &CarDefinition, layout: DriveLayout) -> CarDefinition {
    let mut def = def.clone();
    if layout == def.params.layout() {
        return def;
    }
    let p = &mut def.params;
    p.driveline.layout = layout;
    p.front_lsd = None;
    let front_ratio = def.matched_front_ratio();
    let p = &mut def.params;
    p.centre_diff = (layout == DriveLayout::All).then(|| CentreDiffParams {
        preload: 50.0,
        power_ramp: 0.3,
        coast_ramp: 0.1,
        front_ratio,
        ..CentreDiffParams::open(0.4)
    });
    if layout == DriveLayout::Rear {
        def
    } else {
        with_half_shafts(def, TRANSVERSE_SHAFTS)
    }
}

/// `def`'s driven front on half-shafts of `lengths` [m] (left, right):
/// CV joints placed for them ([`half_shafts`]), the shafts' stiffness
/// split by length (equal lengths: equal halves).
pub fn with_half_shafts(mut def: CarDefinition, lengths: [f64; 2]) -> CarDefinition {
    let cv = half_shafts(&def, lengths);
    let p = &mut def.params;
    let split = (lengths[0] != lengths[1]).then_some(lengths);
    match &mut p.centre_diff {
        Some(c) => c.front_shaft_lengths = split,
        None => p.driveline.shaft_lengths = split,
    }
    p.front.cv_joints = Some(cv);
    def
}

/// CV joints for front half-shafts of `lengths` [m] (left, right): the
/// inner joints 40 mm above the wheel centres (the front tire's loaded
/// radius), the outer ones 30 mm inboard of them.
pub fn half_shafts(def: &CarDefinition, lengths: [f64; 2]) -> CvJointParams {
    let radius = def.front_tire.loaded_radius(def.static_load(true));
    CvJointParams::for_lengths(lengths, def.params.geometry.track_front, radius, SHAFT_RISE, OUTER_INBOARD)
}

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
    /// Understeer gradient off and on power.
    pub on_power: OnPower,
    /// Steering-wheel torque holding the wheel straight, full throttle.
    pub torque_steer: TorqueSteer,
    /// 0-100 km/h, the throttle held at the driven tires' peak slip [s].
    pub zero_to_100_launched: f64,
    /// 100-0 km/h at the best constant pedal, and that pedal.
    pub threshold_braking: Braking,
    pub threshold_pedal: f64,
}

/// Understeer gradient from a ramp steer at 20 m/s [deg/g] with the speed
/// held, and driving 0.25 g against a pull at the CG ([`ramp_gradient`]).
#[derive(Debug, Clone, Copy, Default)]
pub struct OnPower {
    pub held: f64,
    pub pulled: f64,
}

/// Steering-wheel torque [N m] (positive = pulling left) with the wheel
/// held straight, full throttle from rest to 100 km/h ([`torque_steer`]):
/// its mean and its largest magnitude.
#[derive(Debug, Clone, Copy, Default)]
pub struct TorqueSteer {
    pub mean: f64,
    pub peak: f64,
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
            Metric::OnPowerUndersteer => self.on_power.pulled - self.on_power.held,
            Metric::TorqueSteer => self.torque_steer.mean.abs(),
            Metric::ZeroTo100Launched => self.zero_to_100_launched,
            Metric::ThresholdBraking100 => self.threshold_braking.distance,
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

/// The steering's feel about the straight ahead at 100 km/h
/// ([`on_centre`]).
#[derive(Debug, Clone, Copy, Default)]
pub struct OnCentre {
    /// Steering-wheel torque at 0.1 g [N m] (magnitude).
    pub torque_at_tenth_g: f64,
    /// Torque per g from 0 to 0.1 g [N m/g] (least squares through the
    /// origin), and per degree of steering wheel [N m/deg].
    pub gradient: f64,
    pub per_degree: f64,
    /// The rack's own torque at 0.1 g [N m]: without power steering it is
    /// `torque_at_tenth_g`.
    pub rack_at_tenth_g: f64,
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
    acceleration_with(Car::new(def.clone()), kmh, shift_rpm)
}

/// [`acceleration`] with a prepared car (e.g. its aids switched off).
pub fn acceleration_with(mut car: Car, kmh: f64, shift_rpm: f64) -> f64 {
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

/// Standing start, automatic clutch, upshifts at `shift_rpm`, the throttle
/// held where the driven tires are near their peak slip, as a driver or
/// traction control does: full while the fastest driven wheel slips less
/// than 12 % (plus 0.5 m/s at walking pace, where a slip ratio means
/// little), closing by 4 per unit of slip past it (shut at 37 %). Time to
/// `kmh` [s] (NaN if not reached in 30 s).
pub fn launched_acceleration(def: &CarDefinition, kmh: f64, shift_rpm: f64) -> f64 {
    const SLIP: f64 = 0.12;
    let mut car = Car::new(def.clone());
    let driven = def.params.driven_wheels();
    let (mut t, mut slip) = (0.0, 0.0_f64);
    while t < 30.0 {
        let target = SLIP + 0.5 / car.body_velocity().x.max(0.5);
        let throttle = (1.0 - 4.0 * (slip - target)).clamp(0.0, 1.0);
        let out = car.step(&Controls { throttle, ..Default::default() }, DT);
        slip = (0..4).filter(|&i| driven[i]).map(|i| out.corners[i].wheel.slip_ratio).fold(0.0, f64::max);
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

/// Full throttle from rest to `kmh` with the steering wheel held straight
/// (upshifts at `shift_rpm`): the torque the driver's hands hold.
pub fn torque_steer(def: &CarDefinition, kmh: f64, shift_rpm: f64) -> TorqueSteer {
    let mut car = Car::new(def.clone());
    let (mut sum, mut n, mut peak) = (0.0, 0.0_f64, 0.0_f64);
    let mut t = 0.0;
    while t < 30.0 && car.body_velocity().x * 3.6 < kmh {
        let out = car.step(&Controls { throttle: 1.0, ..Default::default() }, DT);
        if out.drivetrain.rpm > shift_rpm {
            car.shift_up();
        }
        sum += out.steering_torque;
        n += 1.0;
        peak = peak.max(out.steering_torque.abs());
        t += DT;
    }
    TorqueSteer { mean: sum / n.max(1.0), peak }
}

/// Understeer gradient [deg/g] from a ramp steer at 20 m/s (8 deg/s at the
/// wheel from 3 s), the speed held by a PI throttle against a pull of
/// `pull_g` at the CG, opposite the motion (0.25 g: a 25 % grade's worth,
/// the driven wheels carrying 0.25 g of drive at a steady speed, with an
/// acceleration's load transfer). From the 0.1-0.4 g range, against the
/// kinematic angle at the speed it is doing.
pub fn ramp_gradient(def: &CarDefinition, pull_g: f64) -> f64 {
    const SPEED: f64 = 20.0;
    let mut car = Car::new(def.clone());
    car.set_speed(SPEED);
    let p = &def.params;
    let weight = p.mass.mass * GRAVITY;
    let mut integral = 0.0;
    let mut pts = Vec::new();
    for i in 0..(20.0 / DT) as usize {
        let t = i as f64 * DT;
        let v = car.body_velocity().x;
        let err = SPEED - v;
        integral = (integral + err * DT).clamp(0.0, 4.0);
        let throttle = (0.5 * err + 0.5 * integral).clamp(0.0, 1.0);
        let sw = (8.0 * (t - 3.0).max(0.0)).to_radians();
        if let Some(back) = (-car.velocity).try_normalize() {
            car.apply_external(back * (pull_g * weight), Vec3::ZERO);
        }
        let out = car.step(&Controls { steering_wheel_angle: sw, throttle, ..Default::default() }, DT);
        let ay = out.acceleration.y / GRAVITY;
        if (0.1..0.4).contains(&ay) {
            let kin = (p.geometry.wheelbase * ay * GRAVITY / (v * v)).to_degrees();
            pts.push((ay, p.steering.rack_angle_deg(sw.to_degrees()) / p.steering.ratio - kin));
        }
        if car.body_velocity().y.abs() > 5.0 || ay > 0.5 {
            break;
        }
    }
    if pts.len() < 3 {
        return f64::NAN;
    }
    let ((a0, d0), (a1, d1)) = (pts[0], pts[pts.len() - 1]);
    (d1 - d0) / (a1 - a0)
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
            lin.push((ay, p.steering.rack_angle_deg(sw.to_degrees()) / p.steering.ratio - kin(ay)));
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

/// A slow ramp steer (2 deg/s at the steering wheel) at 100 km/h, the speed
/// held, to 0.1 g: the torque's build-up about the straight ahead (the
/// on-centre feel; a quasi-static stand-in for the ISO 13674-1 weave).
pub fn on_centre(def: &CarDefinition) -> OnCentre {
    const SPEED: f64 = 100.0 / 3.6;
    const RATE: f64 = 2.0; // deg/s, steering wheel
    let mut car = Car::new(def.clone());
    car.set_speed(SPEED);
    let mut r = OnCentre::default();
    // Settle straight first, then ramp.
    let (settle, mut t) = (1.0_f64, 0.0_f64);
    let (mut sgg, mut sgt, mut sdd, mut sdt) = (0.0, 0.0, 0.0, 0.0);
    while t < settle + 20.0 {
        let sw = (RATE * (t - settle).max(0.0)).to_radians();
        let (throttle, brake) = hold_speed(&car, SPEED);
        let out = car.step(&Controls { steering_wheel_angle: sw, throttle, brake, clutch: None }, DT);
        t += DT;
        if t < settle {
            continue;
        }
        let (ay, tq) = (out.acceleration.y / GRAVITY, -out.steering_torque);
        if ay >= 0.1 {
            r.torque_at_tenth_g = tq;
            r.rack_at_tenth_g = -out.rack_torque;
            break;
        }
        (sgg, sgt) = (sgg + ay * ay, sgt + ay * tq);
        let deg = sw.to_degrees();
        (sdd, sdt) = (sdd + deg * deg, sdt + deg * tq);
    }
    r.gradient = sgt / sgg;
    r.per_degree = sdt / sdd;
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
        let sw = if t >= STEP_AT { p.steering.steering_wheel_for(road) } else { 0.0 };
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
pub fn braking_with(car: Car, kmh: f64) -> Braking {
    braking_at(car, kmh, 1.0)
}

/// The stop from `kmh` at the constant pedal (0.30 to 1 in steps of 0.05)
/// that is shortest, and that pedal: with no ABS in the sim, a stand-in
/// for a road car's published stops.
pub fn threshold_braking(def: &CarDefinition, kmh: f64) -> (Braking, f64) {
    (6..=20)
        .map(|k| f64::from(k) * 0.05)
        .map(|pedal| (braking_at(Car::new(def.clone()), kmh, pedal), pedal))
        .fold((Braking { distance: f64::INFINITY, ..Default::default() }, 0.0), |best, x| if x.0.distance < best.0.distance { x } else { best })
}

/// A stop from `kmh` with the brake pedal held at `pedal` [0..=1].
pub fn braking_at(mut car: Car, kmh: f64, pedal: f64) -> Braking {
    car.set_speed(kmh / 3.6);
    let (mut b, mut t90, mut t20) = (Braking::default(), None, None);
    while car.body_velocity().x > 0.05 && b.time < 10.0 {
        car.step(&Controls { brake: pedal, ..Default::default() }, DT);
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

/// A full-pedal stop through the ABS (APE-264): the stop, and how the
/// front-left wheel's pressure cycles.
#[derive(Debug, Clone, Copy, Default)]
pub struct AbsStop {
    pub braking: Braking,
    /// Pressure dumps a second on the front-left wheel while the ABS works
    /// [Hz], and how long it worked [s].
    pub cycle_hz: f64,
    pub controlled: f64,
    /// The front-left pressure's range over the controlled part, as a
    /// share of full pedal [-].
    pub pressure_range: [f64; 2],
    /// Mean front slip while controlled [-].
    pub mean_front_slip: f64,
}

/// A stop from `kmh` at `pedal` with the aids as `car` has them, the ABS's
/// cycles counted on the front-left wheel.
pub fn abs_braking(car: Car, kmh: f64, pedal: f64) -> AbsStop {
    abs_braking_at(car, kmh, pedal, DT)
}

/// [`abs_braking`] stepped at `dt` [s].
pub fn abs_braking_at(mut car: Car, kmh: f64, pedal: f64, dt: f64) -> AbsStop {
    car.set_speed(kmh / 3.6);
    let mut s = AbsStop { pressure_range: [f64::INFINITY, f64::NEG_INFINITY], ..Default::default() };
    let (mut t90, mut t20) = (None, None);
    let (mut last, mut falling, mut dumps, mut slip, mut n) = (f64::NAN, false, 0, 0.0, 0.0);
    while car.body_velocity().x > 0.05 && s.braking.time < 10.0 {
        let out = car.step(&Controls { brake: pedal, ..Default::default() }, dt);
        let v = car.body_velocity().x;
        s.braking.distance += v * dt;
        s.braking.time += dt;
        if t90.is_none() && v * 3.6 <= 90.0 {
            t90 = Some(s.braking.time);
        }
        if t20.is_none() && v * 3.6 <= 20.0 {
            t20 = Some(s.braking.time);
        }
        let p = out.aids.pressure[0];
        if out.aids.abs[0] {
            s.controlled += dt;
            s.pressure_range = [s.pressure_range[0].min(p), s.pressure_range[1].max(p)];
            slip += -0.5 * (out.corners[0].wheel.slip_ratio + out.corners[1].wheel.slip_ratio);
            n += 1.0;
            let now = p < last - 1e-9;
            if now && !falling {
                dumps += 1;
            }
            falling = now;
        }
        last = p;
    }
    s.braking.mean_decel = match (t90, t20) {
        (Some(a), Some(z)) => (70.0 / 3.6) / (z - a) / GRAVITY,
        _ => f64::NAN,
    };
    s.cycle_hz = if s.controlled > 0.0 { f64::from(dumps) / s.controlled } else { 0.0 };
    s.mean_front_slip = if n > 0.0 { slip / n } else { 0.0 };
    s
}

/// Flat asphalt whose grip is `left` left of the line y = 0 and `right`
/// right of it: a split-friction road (APE-264).
#[derive(Debug, Clone, Copy)]
pub struct SplitMu {
    pub left: f64,
    pub right: f64,
}

impl apex_core::surface::Surface for SplitMu {
    fn contact(&self, p: Vec3) -> apex_core::surface::SurfaceContact {
        let grip = if p.y > 0.0 { self.left } else { self.right };
        apex_core::surface::SurfaceContact {
            point: Vec3::new(p.x, p.y, 0.0),
            normal: Vec3::Z,
            properties: apex_core::surface::SurfaceProperties { grip, ..apex_core::surface::SurfaceProperties::ASPHALT },
        }
    }
}

/// A full-pedal stop on a split-friction road (APE-264), the steering
/// wheel held straight or a driver steering against the yaw.
#[derive(Debug, Clone, Copy, Default)]
pub struct SplitStop {
    pub distance: f64,
    /// The largest steering-wheel angle the driver used [deg] (0 held
    /// straight).
    pub correction: f64,
    /// The heading turned by the stop [deg] (+ left) and the peak yaw rate
    /// [deg/s] (magnitude).
    pub heading: f64,
    pub peak_yaw_rate: f64,
    /// How far the car moved sideways [m] (+ left).
    pub lateral: f64,
}

/// A stop from `kmh` at full pedal with the left wheels on grip `left`
/// and the right on `right`: the wheel held straight, or with `steer` a
/// driver holding the heading (the steering wheel at 12 deg per degree of
/// heading and 1.2 deg per deg/s of yaw rate, after a 0.2 s reaction).
pub fn split_mu_braking(mut car: Car, kmh: f64, left: f64, right: f64, steer: bool) -> SplitStop {
    const REACTION: f64 = 0.2;
    car.set_surface(std::sync::Arc::new(SplitMu { left, right }));
    car.set_speed(kmh / 3.6);
    let mut s = SplitStop::default();
    let mut t = 0.0;
    let mut seen = std::collections::VecDeque::new();
    while car.velocity.length() > 0.05 && t < 15.0 {
        let ahead = car.orientation.rotate(Vec3::X);
        seen.push_back((ahead.y.atan2(ahead.x), car.angular_velocity.z));
        let sw = match (steer, seen.len() as f64 * DT > REACTION) {
            (true, true) => {
                let (heading, yaw) = seen.pop_front().unwrap_or_default();
                -(12.0 * heading + 1.2 * yaw).clamp(-4.0, 4.0)
            }
            _ => 0.0,
        };
        s.correction = s.correction.max(sw.abs().to_degrees());
        car.step(&Controls { steering_wheel_angle: sw, brake: 1.0, ..Default::default() }, DT);
        s.distance += car.velocity.length() * DT;
        s.peak_yaw_rate = s.peak_yaw_rate.max(car.angular_velocity.z.abs().to_degrees());
        t += DT;
    }
    let ahead = car.orientation.rotate(Vec3::X);
    s.heading = ahead.y.atan2(ahead.x).to_degrees();
    s.lateral = car.position.y;
    s
}

/// The steering-wheel angle [rad] that gives 0.3 g at 80 km/h on a slowly
/// increasing steer (13.5 deg/s, FMVSS 126's), the speed held: the sine
/// with dwell's unit amplitude.
pub fn swa_for_03g(def: &CarDefinition) -> f64 {
    let mut car = Car::new(def.clone());
    let speed = 80.0 / 3.6;
    car.set_speed(speed);
    let mut t: f64 = 0.0;
    while t < 30.0 {
        let sw = (13.5_f64 * t).to_radians();
        let (throttle, brake) = hold_speed(&car, speed);
        let out = car.step(&Controls { steering_wheel_angle: sw, throttle, brake, clutch: None }, DT);
        if out.acceleration.y >= 0.3 * GRAVITY {
            return sw;
        }
        t += DT;
    }
    f64::NAN
}

/// FMVSS 126's sine with dwell (APE-264): from 80 km/h, coasting, a 0.7 Hz
/// sine of the steering wheel to the left, held 0.5 s at its second peak.
#[derive(Debug, Clone, Copy, Default)]
pub struct SineWithDwell {
    /// The steering wheel's amplitude [deg].
    pub amplitude: f64,
    /// The yaw rate's peak after the reversal [deg/s].
    pub peak_yaw_rate: f64,
    /// The yaw rate 1.00 s and 1.75 s after the steering ends, as a share
    /// of that peak [%] (FMVSS 126: at most 35 and 20).
    pub yaw_after_1s: f64,
    pub yaw_after_175s: f64,
    /// Lateral displacement 1.07 s after the steering begins [m] (FMVSS
    /// 126: at least 1.83 m for a car this heavy).
    pub lateral_107: f64,
    /// ESC braked a wheel during the test.
    pub esc_braked: bool,
}

/// The sine with dwell at steering-wheel amplitude `amplitude` [rad].
pub fn sine_with_dwell(mut car: Car, amplitude: f64) -> SineWithDwell {
    const F: f64 = 0.7;
    let speed = 80.0 / 3.6;
    car.set_speed(speed);
    // Settle at speed.
    for _ in 0..1000 {
        let (throttle, brake) = hold_speed(&car, speed);
        car.step(&Controls { throttle, brake, ..Default::default() }, DT);
    }
    let (y0, heading) = (car.position, car.orientation.rotate(Vec3::X));
    let left_of = Vec3::new(-heading.y, heading.x, 0.0);
    let quarter = 0.25 / F;
    let (dwell_at, dwell) = (3.0 * quarter, 0.5);
    let end = 4.0 * quarter + dwell;
    let mut r = SineWithDwell { amplitude: amplitude.to_degrees(), ..Default::default() };
    let (mut t, mut yaw1, mut yaw175) = (0.0, f64::NAN, f64::NAN);
    while t < end + 2.0 {
        let sw = if t < dwell_at {
            amplitude * (std::f64::consts::TAU * F * t).sin()
        } else if t < dwell_at + dwell {
            -amplitude
        } else if t < end {
            amplitude * (std::f64::consts::TAU * F * (t - dwell)).sin()
        } else {
            0.0
        };
        let out = car.step(&Controls { steering_wheel_angle: sw, ..Default::default() }, DT);
        t += DT;
        let yaw = car.angular_velocity.z.to_degrees();
        if t > quarter && yaw < r.peak_yaw_rate {
            r.peak_yaw_rate = yaw;
        }
        if (t - 1.07).abs() < 0.5 * DT {
            r.lateral_107 = (car.position - y0).dot(left_of);
        }
        if yaw1.is_nan() && t >= end + 1.0 {
            yaw1 = yaw;
        }
        if yaw175.is_nan() && t >= end + 1.75 {
            yaw175 = yaw;
        }
        r.esc_braked |= out.aids.esc_active;
    }
    r.yaw_after_1s = 100.0 * yaw1 / r.peak_yaw_rate;
    r.yaw_after_175s = 100.0 * yaw175 / r.peak_yaw_rate;
    r.peak_yaw_rate = r.peak_yaw_rate.abs();
    r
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
    let (threshold_braking, threshold_pedal) = threshold_braking(def, 100.0);
    Measurements {
        mass: def.params.mass.mass,
        peak_power,
        peak_power_rpm,
        zero_to_100: acceleration(def, 100.0, 6500.0),
        ramp: ramp_steer(def),
        step: step_steer(def),
        braking: braking(def, 100.0),
        on_power: OnPower { held: ramp_gradient(def, 0.0), pulled: ramp_gradient(def, 0.25) },
        torque_steer: torque_steer(def, 100.0, 6500.0),
        zero_to_100_launched: launched_acceleration(def, 100.0, 6500.0),
        threshold_braking,
        threshold_pedal,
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

    /// The VW Golf VII GTI Performance, the real front-drive car (APE-250),
    /// meets its published and estimated targets.
    #[test]
    fn golf_gti_meets_every_validation_target() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let def = CarDefinition::load(&data, "cars/golf_gti_mk7.toml").expect("car data");
        assert_eq!(def.params.layout(), DriveLayout::Front);
        let m = measure(&def);
        let targets = car_targets("cars/golf_gti_mk7.toml").expect("the Golf has targets");
        let failed: Vec<String> = check(targets, &m)
            .into_iter()
            .filter(|(_, _, ok)| !ok)
            .map(|(t, v, _)| format!("{} = {v:.3} {} not in [{}, {}] ({})", t.name, t.unit, t.min, t.max, t.source))
            .collect();
        assert!(failed.is_empty(), "{failed:#?}\n{m:#?}");
        // With the ABS and traction control (APE-264) full pedal and full
        // throttle come within a few per cent of the best constant pedal
        // and of the throttle held at the tires' peak slip.
        assert!(m.braking.distance < 1.08 * m.threshold_braking.distance, "{:?} {:?}", m.braking, m.threshold_braking);
        assert!(m.zero_to_100 < 1.05 * m.zero_to_100_launched, "{} {}", m.zero_to_100, m.zero_to_100_launched);
        assert_eq!(car_targets("cars/ff1600_placeholder.toml").map(<[Target]>::len), Some(FF1600_TARGETS.len()));
        assert!(car_targets("cars/av21.toml").is_none());
    }

    /// The Golf's progressive rack (APE-274): VW's 2.1 turns lock to lock
    /// (380 deg each way) against 2.49 for its on-centre 14:1 held
    /// constant, the gear quickening to 11:1 towards the lock.
    #[test]
    fn golf_progressive_rack_takes_2_1_turns() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let def = CarDefinition::load(&data, "cars/golf_gti_mk7.toml").expect("car data");
        let s = &def.params.steering;
        let turns = 2.0 * s.lock().to_degrees() / 360.0;
        assert!((turns - 2.1).abs() < 0.03, "{turns} turns lock to lock");
        let car = Car::new(def.clone());
        let mean_gear = |sw: f64| {
            let [(_, l), (_, r)] = car.front_steer(sw);
            2.0 / (l + r)
        };
        assert!((mean_gear(0.0) - 14.0).abs() < 1e-9, "{}", mean_gear(0.0));
        assert!((s.ratio / s.pitch(s.lock()) - 11.0).abs() < 1e-9);
        // `gear` (APE-279): on centre, at the lock and held past it.
        assert_eq!(s.gear(0.0), 14.0);
        assert!((s.gear(-s.lock()) - 11.0).abs() < 1e-9 && (s.gear(2.0 * s.lock()) - 11.0).abs() < 1e-9);
        // Each wheel at the lock as before: the road-wheel lock is the file's.
        let mean_angle = car.front_steer(s.lock()).iter().map(|w| w.0).sum::<f64>() / 2.0;
        assert!((s.road_wheel(s.lock()).to_degrees() - s.max_wheel_angle_deg).abs() < 1e-9);
        assert!((mean_angle.to_degrees() - s.max_wheel_angle_deg).abs() < 0.5, "{}", mean_angle.to_degrees());
        assert!(mean_gear(s.lock()) < 11.5 && mean_gear(0.6) < 14.0, "{} {}", mean_gear(s.lock()), mean_gear(0.6));
    }

    fn golf() -> CarDefinition {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        CarDefinition::load(&data, "cars/golf_gti_mk7.toml").expect("car data")
    }

    /// The Golf with its aids switched as `on` says.
    fn golf_with(def: &CarDefinition, on: crate::DriverAids) -> Car {
        let mut car = Car::new(def.clone());
        car.set_aids(on);
        car
    }

    /// The Golf's ABS (APE-264): full pedal from 100 km/h stops inside the
    /// published band without locking, the fronts cycling round their peak
    /// slip at the handbook's 4-10 Hz; without it the fronts lock. The same
    /// at 360 Hz physics.
    #[test]
    fn golf_abs_stops_short_at_full_pedal() {
        let def = golf();
        let on = abs_braking(Car::new(def.clone()), 100.0, 1.0);
        let off = abs_braking(golf_with(&def, crate::DriverAids::OFF), 100.0, 1.0);
        println!("ABS {on:?}\nnone {off:?}");
        assert!((33.0..=39.0).contains(&on.braking.distance), "{on:?}");
        assert!(off.braking.distance > on.braking.distance + 5.0, "{off:?}");
        assert!((4.0..=10.0).contains(&on.cycle_hz), "{on:?}");
        assert!(on.pressure_range[0] < 0.5 && (0.06..0.14).contains(&on.mean_front_slip), "{on:?}");
        let slow = abs_braking_at(Car::new(def.clone()), 100.0, 1.0, 1.0 / 360.0);
        println!("ABS at 360 Hz {slow:?}");
        assert!((slow.braking.distance - on.braking.distance).abs() < 1.0 && (4.0..=10.0).contains(&slow.cycle_hz), "{slow:?}");
    }

    /// Traction control (APE-264): full throttle from rest makes 100 km/h
    /// in the published band; without it the fronts spin.
    #[test]
    fn golf_traction_control_launches_at_full_throttle() {
        let def = golf();
        let on = acceleration(&def, 100.0, 6500.0);
        let off = acceleration_with(golf_with(&def, crate::DriverAids::OFF), 100.0, 6500.0);
        println!("0-100 km/h: {on:.3} s with traction control, {off:.3} s without");
        assert!((5.9..=7.0).contains(&on) && off > on + 0.5, "{on} {off}");
    }

    /// A full stop on a split-friction road (APE-264), 1.0 on the left and
    /// 0.3 on the right: ESC holds the car nearly straight with the wheel
    /// held, the ABS alone needs the driver to steer, and without aids the
    /// car spins.
    #[test]
    fn golf_split_mu_stop_stays_straight_with_the_aids() {
        let def = golf();
        let abs_only = crate::DriverAids { abs: true, tc: false, esc: false };
        let held = split_mu_braking(Car::new(def.clone()), 100.0, 1.0, 0.3, false);
        let steered = split_mu_braking(golf_with(&def, abs_only), 100.0, 1.0, 0.3, true);
        let none = split_mu_braking(golf_with(&def, crate::DriverAids::OFF), 100.0, 1.0, 0.3, false);
        println!("ESC, held {held:?}\nABS alone, steered {steered:?}\nnone, held {none:?}");
        assert!(held.heading.abs() < 10.0 && held.lateral.abs() < 5.0 && held.distance < 65.0, "{held:?}");
        assert!(steered.heading.abs() < 5.0 && steered.correction < 180.0 && steered.distance < 65.0, "{steered:?}");
        assert!(none.heading.abs() > 45.0, "{none:?}");
    }

    /// ESC (APE-264) in FMVSS 126's sine with dwell: at 5 to 13 times the
    /// angle for 0.3 g (up to 270 deg) the yaw rate settles, 1 s after the
    /// steer to at most 35 % of its peak and 1.75 s after to at most 20 %,
    /// and the car still moves 1.83 m sideways by 1.07 s. Without ESC it
    /// keeps rotating.
    #[test]
    fn golf_esc_passes_sine_with_dwell() {
        let def = golf();
        let unit = swa_for_03g(&def);
        assert!((10.0_f64.to_radians()..40.0_f64.to_radians()).contains(&unit), "{unit}");
        for k in [5.0, 6.5, 8.0, 10.0, 13.0] {
            let amplitude = (k * unit).min(270.0_f64.to_radians());
            let on = sine_with_dwell(Car::new(def.clone()), amplitude);
            println!("x{k}: {on:?}");
            assert!(on.yaw_after_1s <= 35.0 && on.yaw_after_175s <= 20.0 && on.lateral_107 >= 1.83 && on.esc_braked, "x{k}: {on:?}");
        }
        let off = sine_with_dwell(golf_with(&def, crate::DriverAids::OFF), 6.5 * unit);
        println!("no ESC, x6.5: {off:?}");
        assert!(off.yaw_after_1s > 35.0, "{off:?}");
    }

    /// Cars without the aids' tables have none (their steps are as before
    /// APE-264, bit for bit: the aids are skipped entirely).
    #[test]
    fn cars_without_aid_tables_have_no_aids() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        for file in ["cars/ff1600_placeholder.toml", "cars/av21.toml"] {
            let car = Car::new(CarDefinition::load(&data, file).expect("car data"));
            assert_eq!(car.aids(), None, "{file}");
        }
        let all = crate::DriverAids::default();
        assert_eq!(Car::new(golf()).aids(), Some((all, all)));
    }

    /// Without a progressive rack the gear is the file's ratio at every
    /// angle, exactly (APE-279: the contact kick through it is unchanged).
    #[test]
    fn constant_gear_cars_keep_their_ratio() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        for file in ["cars/ff1600_placeholder.toml", "cars/av21.toml"] {
            let def = CarDefinition::load(&data, file).expect("car data");
            let s = &def.params.steering;
            for k in -40..=40 {
                assert_eq!(s.gear(f64::from(k) * 0.1), s.ratio, "{file}");
            }
        }
    }

    /// The Golf's power steering (APE-265): a road car's efforts at the
    /// rim, a lighter on-centre build-up, and through a full-throttle
    /// launch with its shifts the rim never carries more than the rack, nor
    /// against it, while the torque steer is still there.
    #[test]
    fn golf_power_steering_lightens_the_rim() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let def = CarDefinition::load(&data, "cars/golf_gti_mk7.toml").expect("car data");
        let mut bare = def.clone();
        bare.params.steering.assist = None;
        let (r, rb) = (ramp_steer(&def), ramp_steer(&bare));
        assert!((2.5..5.0).contains(&r.torque_at_half_g) && rb.torque_at_half_g > 15.0, "{r:?} {rb:?}");
        assert!((3.0..5.0).contains(&r.torque_peak) && r.torque_peak < 0.25 * rb.torque_peak, "{r:?} {rb:?}");
        let (o, ob) = (on_centre(&def), on_centre(&bare));
        assert!(o.gradient > 0.0 && o.gradient < 0.5 * ob.gradient && (o.rack_at_tenth_g - ob.torque_at_tenth_g).abs() < 0.05, "{o:?} {ob:?}");
        let mut car = Car::new(def.clone());
        let shift = def.params.engine.rev_limit_rpm - 300.0;
        let (mut peak, mut rack_peak, mut sum) = (0.0f64, 0.0f64, 0.0);
        let mut n = 0.0;
        while car.body_velocity().x < 100.0 / 3.6 {
            let out = car.step(&Controls { throttle: 1.0, ..Default::default() }, DT);
            if out.drivetrain.rpm > shift {
                car.shift_up();
            }
            let (felt, rack) = (out.steering_torque, out.rack_torque);
            assert!(felt * rack >= 0.0 && felt.abs() <= rack.abs(), "felt {felt} rack {rack}");
            (peak, rack_peak, sum, n) = (peak.max(felt.abs()), rack_peak.max(rack.abs()), sum + felt, n + 1.0);
        }
        let mean = sum / n;
        println!("launch: rim peak {peak:.2} N m (rack {rack_peak:.2}), mean {mean:+.2}");
        assert!(peak < 0.5 * rack_peak && peak > 2.0 && mean < -0.3, "peak {peak} rack {rack_peak} mean {mean}");
    }

    /// The FF1600 driven through its fronts or all four wheels meets its
    /// layout's estimated targets (APE-218).
    #[test]
    fn layout_variants_meet_their_targets() {
        let def = ff1600();
        for layout in [DriveLayout::Front, DriveLayout::All] {
            let m = measure(&layout_variant(&def, layout));
            let failed: Vec<String> = check(targets(layout), &m)
                .into_iter()
                .filter(|(_, _, ok)| !ok)
                .map(|(t, v, _)| format!("{layout:?}: {} = {v:.3} {} not in [{}, {}]", t.name, t.unit, t.min, t.max))
                .collect();
            assert!(failed.is_empty(), "{failed:#?}\n{:?} {:?}", m.on_power, m.torque_steer);
        }
    }

    /// Torque steer is the shafts' doing: equal half-shafts (0.55 m each,
    /// mirror images) hardly pull, unequal ones do, and the RWD car not at
    /// all (its fronts carry no drive).
    #[test]
    fn equal_half_shafts_do_not_steer_on_power() {
        let def = ff1600();
        let fwd = layout_variant(&def, DriveLayout::Front);
        let unequal = torque_steer(&fwd, 100.0, 6500.0);
        let equal = torque_steer(&with_half_shafts(fwd, [0.55, 0.55]), 100.0, 6500.0);
        let rwd = torque_steer(&def, 100.0, 6500.0);
        println!("torque steer: unequal {unequal:?}, equal {equal:?}, rwd {rwd:?}");
        assert!(equal.mean.abs() < 0.1 * unequal.mean.abs(), "equal {equal:?} vs unequal {unequal:?}");
        assert!(rwd.mean.abs() < 0.1 * unequal.mean.abs(), "rwd {rwd:?}");
    }

    /// The joints' angles follow the suspension and the steer: the hub
    /// rises towards the inner joints (40 mm above it) in bump, flattening
    /// the shafts, and turns away from them with the steer.
    #[test]
    fn cv_joint_angles_follow_the_travel_and_the_steer() {
        let fwd = layout_variant(&ff1600(), DriveLayout::Front);
        let angles = |steering_wheel_angle: f64, push: f64| {
            let mut car = Car::new(fwd.clone());
            let mut out = CarOutput::default();
            for _ in 0..1500 {
                car.apply_external(Vec3::new(0.0, 0.0, -push), Vec3::ZERO);
                out = car.step(&Controls { steering_wheel_angle, clutch: Some(1.0), ..Default::default() }, DT);
            }
            let s = out.corners.map(|c| c.half_shaft);
            assert!(s[2].is_none() && s[3].is_none());
            (s[0].unwrap(), s[1].unwrap(), out.corners[0].travel)
        };
        let (l, r, _) = angles(0.0, 0.0);
        assert!(l.inner_angle > r.inner_angle && l.length < r.length, "the short shaft is the steep one: {l:?} {r:?}");
        let (lb, rb, travel) = angles(0.0, 3000.0);
        assert!(travel > 0.005, "{travel}");
        assert!(lb.inner_angle < l.inner_angle - 0.01 && rb.inner_angle < r.inner_angle, "bump: {lb:?} vs {l:?}");
        let (ls, rs, _) = angles(1.0, 0.0);
        assert!(ls.outer_angle > l.outer_angle + 0.02 && rs.outer_angle > r.outer_angle + 0.02, "steered: {ls:?} {rs:?}");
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
