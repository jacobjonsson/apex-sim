use apex_core::fmath::PortableMath;
use crate::car::{Car, CarOutput, Controls};
use crate::drivetrain::{CentreDiffParams, DriveLayout};
use crate::params::{car_id, CarDefinition, CvJointParams};
use crate::GRAVITY;
use apex_core::math::Vec3;
use serde::Deserialize;
use std::fs;
use std::path::Path;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
pub enum Basis {
    #[serde(rename = "reg")]
    Regulation,
    #[serde(rename = "pub")]
    Published,
    #[serde(rename = "inf")]
    Inferred,
    #[serde(rename = "est")]
    Estimate,
    #[serde(rename = "feel")]
    Feel,
}

impl Basis {
    pub fn label(self) -> &'static str {
        match self {
            Basis::Regulation => "reg",
            Basis::Published => "pub",
            Basis::Inferred => "inf",
            Basis::Estimate => "est",
            Basis::Feel => "feel",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Target {
    #[serde(rename = "metric")]
    pub key: Metric,
    pub name: String,
    pub unit: String,
    pub min: f64,
    pub max: f64,
    pub basis: Basis,
    pub source: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
pub enum Metric {
    #[serde(rename = "mass")]
    Mass,
    #[serde(rename = "peak_power")]
    PeakPower,
    #[serde(rename = "zero_to_100")]
    ZeroTo100,
    #[serde(rename = "max_lateral")]
    MaxLateral,
    #[serde(rename = "understeer_gradient")]
    UndersteerGradient,
    #[serde(rename = "step_steer_rise")]
    StepSteerRise,
    #[serde(rename = "step_steer_overshoot")]
    StepSteerOvershoot,
    #[serde(rename = "braking_distance_100")]
    BrakingDistance100,
    #[serde(rename = "mean_braking_decel")]
    MeanBrakingDecel,
    #[serde(rename = "on_power_understeer")]
    OnPowerUndersteer,
    #[serde(rename = "torque_steer")]
    TorqueSteer,
    #[serde(rename = "zero_to_100_launched")]
    ZeroTo100Launched,
    #[serde(rename = "threshold_braking_100")]
    ThresholdBraking100,
    #[serde(rename = "threshold_decel")]
    ThresholdDecel,
    #[serde(rename = "max_lateral_high_speed")]
    MaxLateralHighSpeed,
    #[serde(rename = "top_speed")]
    TopSpeed,
}

impl Metric {
    pub const ALL: [Metric; 16] = [
        Metric::Mass,
        Metric::PeakPower,
        Metric::ZeroTo100,
        Metric::MaxLateral,
        Metric::UndersteerGradient,
        Metric::StepSteerRise,
        Metric::StepSteerOvershoot,
        Metric::BrakingDistance100,
        Metric::MeanBrakingDecel,
        Metric::OnPowerUndersteer,
        Metric::TorqueSteer,
        Metric::ZeroTo100Launched,
        Metric::ThresholdBraking100,
        Metric::ThresholdDecel,
        Metric::MaxLateralHighSpeed,
        Metric::TopSpeed,
    ];

    pub fn key(self) -> &'static str {
        match self {
            Metric::Mass => "mass",
            Metric::PeakPower => "peak_power",
            Metric::ZeroTo100 => "zero_to_100",
            Metric::MaxLateral => "max_lateral",
            Metric::UndersteerGradient => "understeer_gradient",
            Metric::StepSteerRise => "step_steer_rise",
            Metric::StepSteerOvershoot => "step_steer_overshoot",
            Metric::BrakingDistance100 => "braking_distance_100",
            Metric::MeanBrakingDecel => "mean_braking_decel",
            Metric::OnPowerUndersteer => "on_power_understeer",
            Metric::TorqueSteer => "torque_steer",
            Metric::ZeroTo100Launched => "zero_to_100_launched",
            Metric::ThresholdBraking100 => "threshold_braking_100",
            Metric::ThresholdDecel => "threshold_decel",
            Metric::MaxLateralHighSpeed => "max_lateral_high_speed",
            Metric::TopSpeed => "top_speed",
        }
    }
}

pub const TARGETS_DIR: &str = "targets/validation";

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TargetFile {
    pub car: String,
    #[serde(rename = "target")]
    pub targets: Vec<Target>,
}

impl TargetFile {
    pub fn path_for(car_file: &str) -> String {
        format!("{TARGETS_DIR}/{}.toml", car_id(car_file))
    }

    pub fn parse(text: &str) -> Result<Self, String> {
        let file: Self = toml::from_str(text).map_err(|e| e.to_string())?;
        for (i, t) in file.targets.iter().enumerate() {
            if t.min.is_nan() || t.max.is_nan() || t.min > t.max || t.source.trim().is_empty() || t.name.trim().is_empty() {
                return Err(format!("{}: a target needs a name, a source and min <= max", t.key.key()));
            }
            if file.targets[..i].iter().any(|o| o.key == t.key) {
                return Err(format!("{}: two targets", t.key.key()));
            }
        }
        Ok(file)
    }

    pub fn load(data_dir: &Path, car_file: &str) -> Result<Option<Self>, String> {
        let rel = Self::path_for(car_file);
        let path = data_dir.join(&rel);
        if !path.exists() {
            return Ok(None);
        }
        let text = fs::read_to_string(&path).map_err(|e| format!("reading {}: {e}", path.display()))?;
        let file = Self::parse(&text).map_err(|e| format!("{rel}: {e}"))?;
        if file.car.replace('\\', "/") != car_file.replace('\\', "/") {
            return Err(format!("{rel} is for {}, not {car_file}", file.car));
        }
        Ok(Some(file))
    }
}

pub fn car_targets(data_dir: &Path, car_file: &str) -> Result<Option<Vec<Target>>, String> {
    Ok(TargetFile::load(data_dir, car_file)?.map(|f| f.targets))
}

fn estimate(key: Metric, name: &str, unit: &str, range: [f64; 2], source: &str) -> Target {
    Target { key, name: name.into(), unit: unit.into(), min: range[0], max: range[1], basis: Basis::Estimate, source: source.into() }
}

pub fn fwd_targets() -> Vec<Target> {
    vec![
        estimate(Metric::ZeroTo100, "0-100 km/h", "s", [6.5, 10.5], "traction-limited: mu g Wf / (1 + mu h / L) ~ 0.45 g on 40 % front weight, then spin and shifts"),
        estimate(Metric::OnPowerUndersteer, "understeer change driving 0.25 g (ramp, 20 m/s)", "deg/g", [0.05, 0.8], "the driven fronts spend grip on drive: understeer grows on power"),
        estimate(
            Metric::TorqueSteer,
            "torque steer at the rim (full throttle 0-100)",
            "N m",
            [0.2, 3.0],
            "T tan(beta/2) left less right at the traction limit (~300 N m a wheel, 3-6 deg) through the steering gear; felt, held one-handed",
        ),
    ]
}

pub fn awd_targets() -> Vec<Target> {
    vec![
        estimate(Metric::ZeroTo100, "0-100 km/h", "s", [4.4, 6.5], "power-limited past the first metres: the RWD car's band, a little quicker off the line"),
        estimate(Metric::OnPowerUndersteer, "understeer change driving 0.25 g (ramp, 20 m/s)", "deg/g", [0.0, 0.8], "40 % of the drive on the fronts: understeer grows on power"),
        estimate(Metric::TorqueSteer, "torque steer at the rim (full throttle 0-100)", "N m", [0.05, 2.0], "the FWD band scaled by the front's ~40 % share of the drive"),
    ]
}

pub fn variant_targets(layout: DriveLayout) -> Option<Vec<Target>> {
    match layout {
        DriveLayout::Rear => None,
        DriveLayout::Front => Some(fwd_targets()),
        DriveLayout::All => Some(awd_targets()),
    }
}

pub const TRANSVERSE_SHAFTS: [f64; 2] = [0.40, 0.70];

const SHAFT_RISE: f64 = 0.04;
const OUTER_INBOARD: f64 = 0.03;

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

pub fn half_shafts(def: &CarDefinition, lengths: [f64; 2]) -> CvJointParams {
    let radius = def.front_tire.loaded_radius(def.static_load(true));
    CvJointParams::for_lengths(lengths, def.params.geometry.track_front, radius, SHAFT_RISE, OUTER_INBOARD)
}

const DT: f64 = 1e-3;

#[derive(Debug, Clone, Default)]
pub struct Measurements {
    pub mass: f64,
    pub peak_power: f64,
    pub peak_power_rpm: f64,
    pub zero_to_100: f64,
    pub ramp: RampSteer,
    pub step: StepSteer,
    pub braking: Braking,
    pub on_power: OnPower,
    pub torque_steer: TorqueSteer,
    pub zero_to_100_launched: f64,
    pub threshold_braking: Braking,
    pub threshold_pedal: f64,
    pub high_speed_ramp: RampSteer,
    pub top_speed: f64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct OnPower {
    pub held: f64,
    pub pulled: f64,
}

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
            Metric::ThresholdDecel => self.threshold_braking.mean_decel,
            Metric::MaxLateralHighSpeed => self.high_speed_ramp.max_ay,
            Metric::TopSpeed => self.top_speed * 3.6,
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct RampSteer {
    pub max_ay: f64,
    pub understeer_gradient: f64,
    pub torque_at_half_g: f64,
    pub torque_at_1g: f64,
    pub torque_peak: f64,
    pub torque_peak_ay: f64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct OnCentre {
    pub torque_at_tenth_g: f64,
    pub gradient: f64,
    pub per_degree: f64,
    pub rack_at_tenth_g: f64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct StepSteer {
    pub yaw_rate: f64,
    pub neutral_yaw_rate: f64,
    pub rise: f64,
    pub overshoot: f64,
    pub torque: f64,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Braking {
    pub distance: f64,
    pub time: f64,
    pub mean_decel: f64,
}

fn hold_speed(car: &Car, target: f64) -> (f64, f64) {
    let err = target - car.body_velocity().x;
    ((0.5 * err).clamp(0.0, 1.0), (-0.5 * err).clamp(0.0, 1.0))
}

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

pub const UPSHIFT_SHORT_OF_LIMITER_RPM: f64 = 300.0;

pub fn upshift_rpm(def: &CarDefinition) -> f64 {
    def.params.engine.rev_limit_rpm - UPSHIFT_SHORT_OF_LIMITER_RPM
}

pub fn acceleration(def: &CarDefinition, kmh: f64, shift_rpm: f64) -> f64 {
    acceleration_with(Car::new(def.clone()), kmh, shift_rpm)
}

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

pub fn top_speed(def: &CarDefinition) -> f64 {
    const LIMIT_S: f64 = 120.0;
    const WINDOW_S: f64 = 5.0;
    const SETTLED_GAIN: f64 = 0.1;
    let shift_rpm = upshift_rpm(def);
    let mut car = Car::new(def.clone());
    let window = (WINDOW_S / DT).round() as usize;
    let mut window_start = 0.0;
    for i in 1..=(LIMIT_S / DT).round() as usize {
        let out = car.step(&Controls { throttle: 1.0, ..Default::default() }, DT);
        if out.drivetrain.rpm > shift_rpm {
            car.shift_up();
        }
        if i % window == 0 {
            let v = car.body_velocity().x;
            if v - window_start < SETTLED_GAIN {
                return v;
            }
            window_start = v;
        }
    }
    car.body_velocity().x
}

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
        if let Some(back) = (-car.state.velocity).try_normalize() {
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

pub fn ramp_steer(def: &CarDefinition) -> RampSteer {
    ramp_steer_with(Car::new(def.clone()))
}

pub const RAMP_STEER_SPEED: f64 = 20.0;
pub const HIGH_SPEED_RAMP_STEER_SPEED: f64 = 50.0;

pub fn ramp_steer_with(car: Car) -> RampSteer {
    ramp_steer_at(car, RAMP_STEER_SPEED)
}

pub fn ramp_steer_at(mut car: Car, speed: f64) -> RampSteer {
    const RATE: f64 = 8.0;
    let def = car.definition().clone();
    let p = &def.params;
    car.set_speed(speed);
    let kin = |ay_g: f64| (p.geometry.wheelbase * ay_g * GRAVITY / (speed * speed)).to_degrees();
    let mut r = RampSteer::default();
    let (mut lin, mut half, mut one) = (Vec::new(), None, None);
    let mut t = 0.0;
    while t < 20.0 && car.body_velocity().y.abs() < 5.0 {
        let sw = (RATE * t).to_radians();
        let (throttle, brake) = hold_speed(&car, speed);
        let out = car.step(&Controls { steering_wheel_angle: sw, throttle, brake, clutch: None }, DT);
        let ay = out.acceleration.y / GRAVITY;
        let tq = -out.steering_torque;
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

pub fn on_centre(def: &CarDefinition) -> OnCentre {
    const SPEED: f64 = 100.0 / 3.6;
    const RATE: f64 = 2.0;
    let mut car = Car::new(def.clone());
    car.set_speed(SPEED);
    let mut r = OnCentre::default();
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
            trace.push((t - STEP_AT, car.state.angular_velocity.z.to_degrees()));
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

pub fn braking(def: &CarDefinition, kmh: f64) -> Braking {
    braking_with(Car::new(def.clone()), kmh)
}

pub fn braking_with(car: Car, kmh: f64) -> Braking {
    braking_at(car, kmh, 1.0)
}

pub fn threshold_braking(def: &CarDefinition, kmh: f64) -> (Braking, f64) {
    (6..=20)
        .map(|k| f64::from(k) * 0.05)
        .map(|pedal| (braking_at(Car::new(def.clone()), kmh, pedal), pedal))
        .fold((Braking { distance: f64::INFINITY, ..Default::default() }, 0.0), |best, x| if x.0.distance < best.0.distance { x } else { best })
}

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

#[derive(Debug, Clone, Copy, Default)]
pub struct AbsStop {
    pub braking: Braking,
    pub cycle_hz: f64,
    pub controlled: f64,
    pub pressure_range: [f64; 2],
    pub mean_front_slip: f64,
}

pub fn abs_braking(car: Car, kmh: f64, pedal: f64) -> AbsStop {
    abs_braking_at(car, kmh, pedal, DT)
}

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

#[derive(Debug, Clone, Copy)]
pub struct KerbStrip;

impl KerbStrip {
    fn profile(x: f64, y: f64) -> f64 {
        if y < 0.3 || !(0.0..12.0).contains(&x) {
            return 0.0;
        }
        let ramp = (x / 0.25).min((12.0 - x) / 0.25).min(1.0);
        ramp * (0.03 + 0.006 * (std::f64::consts::TAU * x / 0.5).psin())
    }
}

impl apex_core::surface::Surface for KerbStrip {
    fn contact(&self, p: Vec3) -> apex_core::surface::SurfaceContact {
        let (h, z) = (1e-4, Self::profile(p.x, p.y));
        let slope = (Self::profile(p.x + h, p.y) - Self::profile(p.x - h, p.y)) / (2.0 * h);
        apex_core::surface::SurfaceContact {
            point: Vec3::new(p.x, p.y, z),
            normal: Vec3::new(-slope, 0.0, 1.0).try_normalize().unwrap_or(Vec3::Z),
            properties: apex_core::surface::SurfaceProperties::ASPHALT,
        }
    }

    fn height(&self, p: Vec3) -> f64 {
        Self::profile(p.x, p.y)
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct SplitStop {
    pub distance: f64,
    pub correction: f64,
    pub heading: f64,
    pub peak_yaw_rate: f64,
    pub lateral: f64,
}

pub fn split_mu_braking(mut car: Car, kmh: f64, left: f64, right: f64, steer: bool) -> SplitStop {
    const REACTION: f64 = 0.2;
    car.set_surface(SplitMu { left, right });
    car.set_speed(kmh / 3.6);
    let mut s = SplitStop::default();
    let mut t = 0.0;
    let mut seen = std::collections::VecDeque::new();
    while car.state.velocity.length() > 0.05 && t < 15.0 {
        let ahead = car.state.orientation.rotate(Vec3::X);
        seen.push_back((ahead.y.patan2(ahead.x), car.state.angular_velocity.z));
        let sw = match (steer, seen.len() as f64 * DT > REACTION) {
            (true, true) => {
                let (heading, yaw) = seen.pop_front().unwrap_or_default();
                -(12.0 * heading + 1.2 * yaw).clamp(-4.0, 4.0)
            }
            _ => 0.0,
        };
        s.correction = s.correction.max(sw.abs().to_degrees());
        car.step(&Controls { steering_wheel_angle: sw, brake: 1.0, ..Default::default() }, DT);
        s.distance += car.state.velocity.length() * DT;
        s.peak_yaw_rate = s.peak_yaw_rate.max(car.state.angular_velocity.z.abs().to_degrees());
        t += DT;
    }
    let ahead = car.state.orientation.rotate(Vec3::X);
    s.heading = ahead.y.patan2(ahead.x).to_degrees();
    s.lateral = car.state.position.y;
    s
}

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

#[derive(Debug, Clone, Copy, Default)]
pub struct SineWithDwell {
    pub amplitude: f64,
    pub peak_yaw_rate: f64,
    pub yaw_after_1s: f64,
    pub yaw_after_175s: f64,
    pub lateral_107: f64,
    pub esc_braked: bool,
}

pub fn sine_with_dwell(mut car: Car, amplitude: f64) -> SineWithDwell {
    const F: f64 = 0.7;
    let speed = 80.0 / 3.6;
    car.set_speed(speed);
    for _ in 0..1000 {
        let (throttle, brake) = hold_speed(&car, speed);
        car.step(&Controls { throttle, brake, ..Default::default() }, DT);
    }
    let (y0, heading) = (car.state.position, car.state.orientation.rotate(Vec3::X));
    let left_of = Vec3::new(-heading.y, heading.x, 0.0);
    let quarter = 0.25 / F;
    let (dwell_at, dwell) = (3.0 * quarter, 0.5);
    let end = 4.0 * quarter + dwell;
    let mut r = SineWithDwell { amplitude: amplitude.to_degrees(), ..Default::default() };
    let (mut t, mut yaw1, mut yaw175) = (0.0, f64::NAN, f64::NAN);
    while t < end + 2.0 {
        let sw = if t < dwell_at {
            amplitude * (std::f64::consts::TAU * F * t).psin()
        } else if t < dwell_at + dwell {
            -amplitude
        } else if t < end {
            amplitude * (std::f64::consts::TAU * F * (t - dwell)).psin()
        } else {
            0.0
        };
        let out = car.step(&Controls { steering_wheel_angle: sw, ..Default::default() }, DT);
        t += DT;
        let yaw = car.state.angular_velocity.z.to_degrees();
        if t > quarter && yaw < r.peak_yaw_rate {
            r.peak_yaw_rate = yaw;
        }
        if (t - 1.07).abs() < 0.5 * DT {
            r.lateral_107 = (car.state.position - y0).dot(left_of);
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

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FadeTest {
    pub speed: f64,
    pub pedal: f64,
    pub cruise: f64,
    pub stops: usize,
}

pub const FADE_STOP_SPEED: f64 = 1.0;

impl FadeTest {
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

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Stop {
    pub distance: f64,
    pub time: f64,
    pub mean_decel: f64,
    pub disc_start: f64,
    pub disc_peak: f64,
    pub pad_peak: f64,
    pub rear_disc_peak: f64,
    pub friction: f64,
    pub caliper_peak: f64,
    pub vapour_peak: f64,
    pub travel_peak: f64,
}

pub fn repeated_stops(car: Car, test: &FadeTest, each: impl FnMut(f64, &Car, &Controls, &CarOutput)) -> Vec<Stop> {
    repeated_stops_car(car, test, each).0
}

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

pub fn measure(def: &CarDefinition) -> Measurements {
    let (peak_power, peak_power_rpm) = peak_power(def);
    let (threshold_braking, threshold_pedal) = threshold_braking(def, 100.0);
    let shift = upshift_rpm(def);
    Measurements {
        mass: def.params.mass.mass,
        peak_power,
        peak_power_rpm,
        zero_to_100: acceleration(def, 100.0, shift),
        ramp: ramp_steer(def),
        step: step_steer(def),
        braking: braking(def, 100.0),
        on_power: OnPower { held: ramp_gradient(def, 0.0), pulled: ramp_gradient(def, 0.25) },
        torque_steer: torque_steer(def, 100.0, shift),
        zero_to_100_launched: launched_acceleration(def, 100.0, shift),
        threshold_braking,
        threshold_pedal,
        high_speed_ramp: ramp_steer_at(Car::new(def.clone()), HIGH_SPEED_RAMP_STEER_SPEED),
        top_speed: top_speed(def),
    }
}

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

    fn ff1600() -> CarDefinition {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car data")
    }

    fn ff1600_targets() -> Vec<Target> {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        car_targets(&data, "cars/ff1600_placeholder.toml").expect("targets file").expect("the FF1600 has targets")
    }

    #[test]
    fn the_ff1600_targets_come_from_its_file() {
        let t = ff1600_targets();
        assert_eq!(t.len(), 9);
        assert_eq!(TargetFile::path_for("cars/ff1600_placeholder.toml"), "targets/validation/ff1600.toml");
        let mass = t.iter().find(|t| t.key == Metric::Mass).unwrap();
        assert_eq!((mass.min, mass.max, mass.basis, mass.unit.as_str()), (500.0, 510.0, Basis::Regulation, "kg"));
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        assert!(car_targets(&data, "cars/other.toml").expect("no file is no targets").is_none());
        for m in Metric::ALL {
            let text = format!("car = \"x\"\n[[target]]\nmetric = \"{}\"\nname = \"n\"\nunit = \"u\"\nmin = 0.0\nmax = 1.0\nbasis = \"feel\"\nsource = \"s\"\n", m.key());
            assert_eq!(TargetFile::parse(&text).expect("parses").targets[0].key, m);
        }
        let bad = |extra: &str| TargetFile::parse(&format!("car = \"x\"\n[[target]]\nmetric = \"mass\"\nname = \"n\"\nunit = \"u\"\nbasis = \"est\"\nsource = \"s\"\n{extra}"));
        assert!(bad("min = 2.0\nmax = 1.0").is_err());
        assert!(bad("min = 0.0\nmax = 1.0\n[[target]]\nmetric = \"mass\"\nname = \"n\"\nunit = \"u\"\nmin = 0.0\nmax = 1.0\nbasis = \"est\"\nsource = \"s\"").is_err());
        assert!(bad("min = 0.0\nmax = 1.0\nguess = 1").is_err());
    }

    #[test]
    fn car_ids_drop_the_placeholder_suffix() {
        use crate::params::{car_file_for, car_id};
        assert_eq!(car_id("cars/ff1600_placeholder.toml"), "ff1600");
        assert_eq!(car_id("cars\\f4.toml"), "f4");
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        assert_eq!(car_file_for(&data, "ff1600").as_deref(), Some("cars/ff1600_placeholder.toml"));
        assert_eq!(car_file_for(&data, "nope"), None);
    }

    #[test]
    fn ff1600_meets_every_validation_target() {
        let m = measure(&ff1600());
        let failed: Vec<String> = check(&ff1600_targets(), &m)
            .into_iter()
            .filter(|(_, _, ok)| !ok)
            .map(|(t, v, _)| format!("{} = {v:.3} {} not in [{}, {}] ({})", t.name, t.unit, t.min, t.max, t.source))
            .collect();
        assert!(failed.is_empty(), "{failed:#?}\n{m:#?}");
    }

    #[test]
    fn cars_without_aid_tables_have_no_aids() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let car = Car::new(CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car data"));
        assert_eq!(car.aids(), None);
    }

    #[test]
    fn constant_gear_cars_keep_their_ratio() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car data");
        let s = &def.params.steering;
        for k in -40..=40 {
            assert_eq!(s.gear(f64::from(k) * 0.1), s.ratio);
        }
    }

    #[test]
    fn layout_variants_meet_their_targets() {
        let def = ff1600();
        for layout in [DriveLayout::Front, DriveLayout::All] {
            let m = measure(&layout_variant(&def, layout));
            let failed: Vec<String> = check(&variant_targets(layout).expect("a variant's targets"), &m)
                .into_iter()
                .filter(|(_, _, ok)| !ok)
                .map(|(t, v, _)| format!("{layout:?}: {} = {v:.3} {} not in [{}, {}]", t.name, t.unit, t.min, t.max))
                .collect();
            assert!(failed.is_empty(), "{failed:#?}\n{:?} {:?}", m.on_power, m.torque_steer);
        }
    }

    #[test]
    fn equal_half_shafts_do_not_steer_on_power() {
        let def = ff1600();
        let fwd = layout_variant(&def, DriveLayout::Front);
        let unequal = torque_steer(&fwd, 100.0, upshift_rpm(&fwd));
        let equal = torque_steer(&with_half_shafts(fwd.clone(), [0.55, 0.55]), 100.0, upshift_rpm(&fwd));
        let rwd = torque_steer(&def, 100.0, upshift_rpm(&def));
        println!("torque steer: unequal {unequal:?}, equal {equal:?}, rwd {rwd:?}");
        assert!(equal.mean.abs() < 0.1 * unequal.mean.abs(), "equal {equal:?} vs unequal {unequal:?}");
        assert!(rwd.mean.abs() < 0.1 * unequal.mean.abs(), "rwd {rwd:?}");
    }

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
        let b = braking(&ff1600(), 100.0);
        let ideal = (100.0_f64 / 3.6).powi(2) / (2.0 * b.mean_decel * GRAVITY);
        assert!((b.distance / ideal - 1.0).abs() < 0.12, "{b:?} vs {ideal:.1} m");
    }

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
        assert!((brush.max_ay / mf.max_ay - 1.0).abs() < 0.05, "brush {brush:?} vs MF {mf:?}");
        assert!((brush.understeer_gradient - mf.understeer_gradient).abs() < 0.2, "brush {brush:?} vs MF {mf:?}");
        let b = braking_with(car(crate::TireModel::Brush), 100.0);
        let bm = braking_with(car(crate::TireModel::MagicFormula), 100.0);
        assert!(b.mean_decel > bm.mean_decel, "{b:?}");
        let mut c = car(crate::TireModel::Brush);
        c.place(1.0, 2.0, 0.5);
        assert_eq!(c.tire_model(), crate::TireModel::Brush);
    }

    #[test]
    fn a_heavier_car_fails_the_mass_target() {
        let mut def = ff1600();
        def.params.mass.mass = 560.0;
        let m = Measurements { mass: def.params.mass.mass, ..Default::default() };
        let targets = ff1600_targets();
        let mass = check(&targets, &m).into_iter().find(|(t, _, _)| t.key == Metric::Mass).unwrap();
        assert!(!mass.2);
    }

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
        assert!(last.distance > 1.08 * best.distance && last.friction < 0.85, "{last:?} vs {best:?}");
        for w in stops.windows(2) {
            assert!(w[1].disc_peak > w[0].disc_peak, "{stops:#?}");
        }
        assert!(last.disc_peak - stops[stops.len() - 2].disc_peak < 5.0, "not settled: {stops:#?}");
    }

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
        let (at, worst) = wet.iter().enumerate().map(|(i, s)| (i, s.distance)).fold((0, 0.0), |a, b| if b.1 > a.1 { b } else { a });
        assert!(worst > 1.8 * dry[floored].distance, "{worst} vs {}", dry[floored].distance);
        let back = wet[at + 1..].iter().map(|s| s.distance).fold(f64::INFINITY, f64::min);
        assert!(back < 0.5 * worst, "it comes back as the fluid condenses: {wet:#?}");
    }
}
