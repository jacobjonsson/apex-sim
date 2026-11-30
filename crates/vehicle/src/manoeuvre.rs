use apex_core::fmath::PortableMath;
use crate::car::{Car, CarOutput, Controls, FL, FR, RL, RR};
use crate::params::CarDefinition;
use crate::validation::{self, Metric};
use crate::GRAVITY;
use apex_core::math::Vec3;
use apex_tire::targets::{self, LoadTarget, TuningTire};
use serde::Deserialize;
use std::f64::consts::TAU;
use std::fs;
use std::path::Path;

pub const DT: f64 = 1e-3;
pub const TEST_SPEED: f64 = 80.0 / 3.6;
pub const STEADY_RAMP_DEG_PER_S: f64 = 4.0;
pub const STEP_LATERAL_G: f64 = 0.4;
pub const STEP_RATE_DEG_PER_S: f64 = 400.0;
pub const LINEAR_RANGE_G: (f64, f64) = (0.1, 0.4);
pub const TRANSFER_RANGE_G: (f64, f64) = (0.1, 1.0);
pub const SWEEP_HZ: [f64; 14] = [0.2, 0.3, 0.4, 0.5, 0.7, 0.85, 1.0, 1.2, 1.4, 1.7, 2.0, 2.5, 3.0, 4.0];
pub const PHASE_AT_HZ: f64 = 1.0;
pub const TIRE_SWEEP_POINTS: usize = 121;

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Sample {
    pub t: f64,
    pub speed: f64,
    pub steering_wheel_deg: f64,
    pub road_wheel_deg: f64,
    pub yaw_rate_deg: f64,
    pub ay_g: f64,
    pub ax_g: f64,
    pub sideslip_deg: f64,
    pub roll_deg: f64,
    pub pitch_deg: f64,
    pub fz: [f64; 4],
    pub downforce: [f64; 2],
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FrequencyPoint {
    pub hz: f64,
    pub yaw_gain: f64,
    pub yaw_phase_deg: f64,
    pub ay_gain: f64,
    pub ay_phase_deg: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TirePoint {
    pub slip: f64,
    pub mu_front: f64,
    pub mu_rear: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct TireCurves {
    pub lateral: Vec<TirePoint>,
    pub longitudinal: Vec<TirePoint>,
    pub static_loads: [f64; 2],
    pub lateral_loads: [f64; 2],
    pub longitudinal_loads: [f64; 2],
    pub peak_mu_y: [f64; 2],
    pub peak_mu_x: [f64; 2],
    pub targets_mu_y: [Option<LoadTarget>; 2],
    pub targets_mu_x: [Option<LoadTarget>; 2],
}

#[derive(Debug, Clone, PartialEq)]
pub struct Value {
    pub key: &'static str,
    pub name: &'static str,
    pub unit: &'static str,
    pub value: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Suite {
    pub steady: Vec<Sample>,
    pub step: Vec<Sample>,
    pub step_steering_wheel_deg: f64,
    pub sweep: Vec<FrequencyPoint>,
    pub braking: Vec<Sample>,
    pub braking_pedal: f64,
    pub acceleration: Vec<Sample>,
    pub upshift_rpm: f64,
    pub tires: Option<TireCurves>,
    pub static_front_share: f64,
    pub values: Vec<Value>,
}

impl Suite {
    pub fn value(&self, key: &str) -> Option<f64> {
        self.values.iter().find(|v| v.key == key).map(|v| v.value)
    }
}

pub fn run(def: &CarDefinition) -> Suite {
    let p = &def.params;
    let steady = steady_state(def);
    let step_sw = steering_for(&steady, STEP_LATERAL_G);
    let step = step_steer(def, step_sw);
    let sweep = frequency_response(def, step_sw);
    let (stop, braking_pedal) = validation::threshold_braking(def, 100.0);
    let braking = braking_trace(def, braking_pedal);
    let acceleration = acceleration_trace(def);
    let tires = tire_curves(def);
    let static_front_share = 100.0 * p.mass.weight_front;

    let mut values = Vec::new();
    let mut add = |key, name, unit, value| values.push(Value { key, name, unit, value });

    let lin: Vec<&Sample> = steady.iter().filter(|s| (LINEAR_RANGE_G.0..LINEAR_RANGE_G.1).contains(&s.ay_g)).collect();
    let kin = |s: &Sample| (p.geometry.wheelbase * s.ay_g * GRAVITY / (s.speed * s.speed)).to_degrees();
    add("steady.max_lateral", "max steady lateral (4 deg/s ramp, 80 km/h)", "g", steady.iter().map(|s| s.ay_g).fold(0.0, f64::max));
    add("steady.understeer_gradient", "understeer gradient (0.1-0.4 g)", "deg/g", slope(lin.iter().map(|s| (s.ay_g, s.road_wheel_deg - kin(s)))));
    add("steady.steering_gradient", "steering-wheel gradient (0.1-0.4 g)", "deg/g", slope(lin.iter().map(|s| (s.ay_g, s.steering_wheel_deg))));
    add("steady.sideslip_gradient", "CG sideslip gradient (0.1-0.4 g)", "deg/g", slope(lin.iter().map(|s| (s.ay_g, s.sideslip_deg))));
    add("steady.roll_gradient", "roll gradient (0.1-0.4 g)", "deg/g", slope(lin.iter().map(|s| (s.ay_g, s.roll_deg))));

    let transfer: Vec<&Sample> = steady.iter().filter(|s| (TRANSFER_RANGE_G.0..TRANSFER_RANGE_G.1).contains(&s.ay_g)).collect();
    let (tf, tr) = (p.geometry.track_front, p.geometry.track_rear);
    let front = slope(transfer.iter().map(|s| (s.ay_g * GRAVITY, lateral_transfer(s, true))));
    let rear = slope(transfer.iter().map(|s| (s.ay_g * GRAVITY, lateral_transfer(s, false))));
    add("transfer.lateral_vs_theory", "lateral load transfer / m ay h (0.1-1.0 g)", "-", (front * tf + rear * tr) / (p.mass.mass * p.mass.cg_height));
    add("transfer.lateral_front_share", "front share of lateral load transfer (LLTD)", "%", 100.0 * front * tf / (front * tf + rear * tr));
    add("transfer.lateral_front_share_over_static", "LLTD less static front weight", "points", 100.0 * front * tf / (front * tf + rear * tr) - static_front_share);

    let long_theory = p.mass.mass * p.mass.cg_height / p.geometry.wheelbase;
    let decel: Vec<&Sample> = braking.iter().filter(|s| s.speed * 3.6 <= 90.0 && s.speed * 3.6 >= 30.0).collect();
    let dive = ratio_of_means(decel.iter().map(|s| (-s.ax_g * GRAVITY * long_theory, transfer_since_rest(s, &braking[0], true))));
    add("transfer.braking_vs_theory", "braking load transfer to the front, less downforce, / m ax h / L (90-30 km/h)", "-", dive);
    add("braking.pitch_gradient", "braking pitch, nose down (90-30 km/h)", "deg/g", slope(decel.iter().map(|s| (-s.ax_g, braking[0].pitch_deg - s.pitch_deg))));
    add("braking.distance_100", "100-0 km/h, best constant pedal", "m", stop.distance);
    add("braking.mean_decel", "mean decel 90-20 km/h, best constant pedal", "g", stop.mean_decel);
    let drive: Vec<&Sample> = acceleration.iter().filter(|s| s.t >= 0.3 && s.ax_g > 0.05).collect();
    let squat = ratio_of_means(drive.iter().map(|s| (s.ax_g * GRAVITY * long_theory, transfer_since_rest(s, &acceleration[0], false))));
    add("transfer.traction_vs_theory", "traction load transfer to the rear, less downforce, / m ax h / L (0-100 km/h)", "-", squat);
    add("acceleration.pitch_gradient", "acceleration pitch, nose up", "deg/g", slope(drive.iter().map(|s| (s.ax_g, s.pitch_deg - acceleration[0].pitch_deg))));
    add("acceleration.zero_to_100", "0-100 km/h", "s", validation::acceleration(def, 100.0, validation::upshift_rpm(def)));

    let first = step.iter().position(|s| s.steering_wheel_deg >= 0.5 * step_sw).map_or(0.0, |i| step[i].t);
    let r_steady = step.last().map_or(f64::NAN, |s| s.yaw_rate_deg);
    let ay_steady = step.last().map_or(f64::NAN, |s| s.ay_g);
    let after = |pred: &dyn Fn(&Sample) -> bool| step.iter().find(|s| s.t >= first && pred(s)).map_or(f64::NAN, |s| (s.t - first) * 1e3);
    let peak = step.iter().fold(Sample::default(), |b, s| if s.yaw_rate_deg > b.yaw_rate_deg { *s } else { b });
    add("step.yaw_response_time", "step steer yaw rate response time (50 % steer to 90 %)", "ms", after(&|s| s.yaw_rate_deg >= 0.9 * r_steady));
    add("step.yaw_peak_time", "step steer yaw rate peak time (from 50 % steer)", "ms", (peak.t - first) * 1e3);
    add("step.yaw_overshoot", "step steer yaw rate overshoot", "%", 100.0 * (peak.yaw_rate_deg / r_steady - 1.0));
    add("step.lateral_response_time", "step steer lateral acceleration response time (50 % steer to 90 %)", "ms", after(&|s| s.ay_g >= 0.9 * ay_steady));
    add("step.steady_yaw_gain", "step steer steady yaw rate per steering-wheel degree", "1/s", r_steady / step_sw);

    let low = sweep[0];
    let at = |hz: f64| sweep.iter().find(|f| (f.hz - hz).abs() < 1e-9).copied().unwrap_or_default();
    let top = sweep.iter().fold(low, |b, f| if f.yaw_gain > b.yaw_gain { *f } else { b });
    let bandwidth = sweep.windows(2).find(|w| w[1].ay_gain < std::f64::consts::FRAC_1_SQRT_2 * low.ay_gain).map_or(f64::NAN, |w| crossing(w[0].hz, w[0].ay_gain, w[1].hz, w[1].ay_gain, std::f64::consts::FRAC_1_SQRT_2 * low.ay_gain));
    add("sweep.yaw_gain_low", "yaw rate gain at 0.2 Hz per steering-wheel degree", "1/s", low.yaw_gain);
    add("sweep.yaw_gain_peak_ratio", "yaw rate gain peak / gain at 0.2 Hz", "-", top.yaw_gain / low.yaw_gain);
    add("sweep.yaw_gain_peak_hz", "yaw rate gain peak frequency", "Hz", top.hz);
    add("sweep.yaw_phase_1hz", "yaw rate phase lag at 1 Hz", "deg", -at(PHASE_AT_HZ).yaw_phase_deg);
    add("sweep.lateral_phase_1hz", "lateral acceleration phase lag at 1 Hz", "deg", -at(PHASE_AT_HZ).ay_phase_deg);
    add("sweep.lateral_bandwidth", "lateral acceleration -3 dB bandwidth", "Hz", bandwidth);

    if let Some(t) = &tires {
        add("tire.front_peak_mu_y", "front tire peak mu_y at its target load", "-", t.peak_mu_y[0]);
        add("tire.rear_peak_mu_y", "rear tire peak mu_y at its target load", "-", t.peak_mu_y[1]);
        add("tire.front_peak_mu_x", "front tire peak mu_x at its target load", "-", t.peak_mu_x[0]);
        add("tire.rear_peak_mu_x", "rear tire peak mu_x at its target load", "-", t.peak_mu_x[1]);
    }

    Suite { steady, step, step_steering_wheel_deg: step_sw, sweep, braking, braking_pedal, acceleration, upshift_rpm: validation::upshift_rpm(def), tires, static_front_share, values }
}

fn lateral_transfer(s: &Sample, front: bool) -> f64 {
    let (l, r) = if front { (FL, FR) } else { (RL, RR) };
    0.5 * (s.fz[r] - s.fz[l])
}

fn axle_load(s: &Sample, front: bool) -> f64 {
    if front { s.fz[FL] + s.fz[FR] } else { s.fz[RL] + s.fz[RR] }
}

fn transfer_since_rest(s: &Sample, rest: &Sample, front: bool) -> f64 {
    axle_load(s, front) - s.downforce[usize::from(!front)] - axle_load(rest, front)
}

fn crossing(x0: f64, y0: f64, x1: f64, y1: f64, y: f64) -> f64 {
    x0 + (y - y0) * (x1 - x0) / (y1 - y0)
}

fn ratio_of_means(points: impl Iterator<Item = (f64, f64)>) -> f64 {
    let (theory, measured) = points.fold((0.0, 0.0), |(a, b), (x, y)| (a + x, b + y));
    measured / theory
}

pub fn slope(points: impl Iterator<Item = (f64, f64)>) -> f64 {
    let (mut n, mut sx, mut sy, mut sxx, mut sxy) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for (x, y) in points {
        n += 1.0;
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
    }
    let d = n * sxx - sx * sx;
    if n < 3.0 || d.abs() < 1e-12 { f64::NAN } else { (n * sxy - sx * sy) / d }
}

struct SpeedHold {
    target: f64,
    integral: f64,
}

impl SpeedHold {
    fn new(target: f64) -> Self {
        Self { target, integral: 0.0 }
    }

    fn controls(&mut self, car: &Car, steering_wheel_angle: f64) -> Controls {
        let err = self.target - car.body_velocity().x;
        self.integral = (self.integral + err * DT).clamp(-2.0, 4.0);
        let u = 0.5 * err + 0.5 * self.integral;
        Controls { steering_wheel_angle, throttle: u.clamp(0.0, 1.0), brake: (-u).clamp(0.0, 1.0), clutch: None }
    }
}

fn sample(t: f64, car: &Car, c: &Controls, out: &CarOutput) -> Sample {
    let v = car.body_velocity();
    let q = car.state.orientation;
    let steering = &car.definition().params.steering;
    let sw = c.steering_wheel_angle.to_degrees();
    Sample {
        t,
        speed: v.x,
        steering_wheel_deg: sw,
        road_wheel_deg: steering.rack_angle_deg(sw) / steering.ratio,
        yaw_rate_deg: car.state.angular_velocity.z.to_degrees(),
        ay_g: out.acceleration.y / GRAVITY,
        ax_g: out.acceleration.x / GRAVITY,
        sideslip_deg: v.y.patan2(v.x.abs().max(0.1)).to_degrees(),
        roll_deg: q.rotate(Vec3::Y).z.pasin().to_degrees(),
        pitch_deg: q.rotate(Vec3::X).z.pasin().to_degrees(),
        fz: [FL, FR, RL, RR].map(|i| out.corners[i].fz),
        downforce: out.aero.downforce,
    }
}

pub const SETTLE_MIN_S: f64 = 1.0;
pub const SETTLE_MAX_S: f64 = 30.0;
pub const SETTLED_SPEED_ERROR: f64 = 0.01;
pub const SETTLED_ACCEL: f64 = 0.01;

fn at_speed(def: &CarDefinition) -> (Car, SpeedHold) {
    let mut car = Car::new(def.clone());
    car.set_speed(TEST_SPEED);
    let mut hold = SpeedHold::new(TEST_SPEED);
    for i in 1..=(SETTLE_MAX_S / DT) as usize {
        let before = car.body_velocity().x;
        let c = hold.controls(&car, 0.0);
        car.step(&c, DT);
        let v = car.body_velocity().x;
        let settled = (TEST_SPEED - v).abs() < SETTLED_SPEED_ERROR && ((v - before) / DT).abs() < SETTLED_ACCEL;
        if i as f64 * DT >= SETTLE_MIN_S && settled {
            break;
        }
    }
    (car, hold)
}

pub fn steady_state(def: &CarDefinition) -> Vec<Sample> {
    let (mut car, mut hold) = at_speed(def);
    let mut trace = Vec::new();
    let mut best = 0.0_f64;
    for i in 0..(60.0 / DT) as usize {
        let t = i as f64 * DT;
        let c = hold.controls(&car, (STEADY_RAMP_DEG_PER_S * t).to_radians());
        let out = car.step(&c, DT);
        let s = sample(t, &car, &c, &out);
        best = best.max(s.ay_g);
        trace.push(s);
        if car.body_velocity().y.abs() > 3.0 || (best > 0.5 && s.ay_g < 0.9 * best) {
            break;
        }
    }
    trace
}

pub fn steering_for(steady: &[Sample], ay_g: f64) -> f64 {
    steady.windows(2).find(|w| w[1].ay_g >= ay_g).map_or(f64::NAN, |w| crossing(w[0].steering_wheel_deg, w[0].ay_g, w[1].steering_wheel_deg, w[1].ay_g, ay_g))
}

pub fn step_steer(def: &CarDefinition, steering_wheel_deg: f64) -> Vec<Sample> {
    const START: f64 = 0.5;
    let (mut car, mut hold) = at_speed(def);
    let mut trace = Vec::new();
    for i in 0..(4.0 / DT) as usize {
        let t = i as f64 * DT;
        let sw = (STEP_RATE_DEG_PER_S * (t - START)).clamp(0.0, steering_wheel_deg);
        let c = hold.controls(&car, sw.to_radians());
        let out = car.step(&c, DT);
        trace.push(sample(t, &car, &c, &out));
    }
    trace
}

pub fn frequency_response(def: &CarDefinition, amplitude_deg: f64) -> Vec<FrequencyPoint> {
    SWEEP_HZ.iter().map(|&hz| sine(def, hz, amplitude_deg)).collect()
}

fn sine(def: &CarDefinition, hz: f64, amplitude_deg: f64) -> FrequencyPoint {
    let period = 1.0 / hz;
    let settle = (2.0 * period).max(2.0);
    let cycles = (3.0 * hz).ceil().max(3.0);
    let (mut car, mut hold) = at_speed(def);
    let steps = ((settle + cycles * period) / DT).round() as usize;
    let first = (settle / DT).round() as usize;
    let w = TAU * hz;
    let (mut ys, mut yc, mut as_, mut ac, mut n) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for i in 0..steps {
        let t = i as f64 * DT;
        let c = hold.controls(&car, (amplitude_deg * (w * t).psin()).to_radians());
        let out = car.step(&c, DT);
        if i >= first {
            let tt = (i + 1) as f64 * DT;
            let (s, co) = (w * tt).psin_cos();
            let r = car.state.angular_velocity.z.to_degrees();
            let ay = out.acceleration.y / GRAVITY;
            ys += r * s;
            yc += r * co;
            as_ += ay * s;
            ac += ay * co;
            n += 1.0;
        }
    }
    let gain_phase = |s: f64, c: f64| ((2.0 / n) * s.phypot(c) / amplitude_deg, c.patan2(s).to_degrees());
    let (yaw_gain, yaw_phase_deg) = gain_phase(ys, yc);
    let (ay_gain, ay_phase_deg) = gain_phase(as_, ac);
    FrequencyPoint { hz, yaw_gain, yaw_phase_deg, ay_gain, ay_phase_deg }
}

pub fn braking_trace(def: &CarDefinition, pedal: f64) -> Vec<Sample> {
    let mut car = Car::new(def.clone());
    car.set_speed(100.0 / 3.6);
    let mut trace = Vec::new();
    let coast = Controls::default();
    let out = car.step(&coast, DT);
    trace.push(sample(0.0, &car, &coast, &out));
    let mut t = DT;
    while car.body_velocity().x > 0.5 && t < 10.0 {
        let c = Controls { brake: pedal, ..Default::default() };
        let out = car.step(&c, DT);
        trace.push(sample(t, &car, &c, &out));
        t += DT;
    }
    trace
}

pub fn acceleration_trace(def: &CarDefinition) -> Vec<Sample> {
    let mut car = Car::new(def.clone());
    let rest = Controls::default();
    let mut out = CarOutput::default();
    for _ in 0..(1.0 / DT) as usize {
        out = car.step(&Controls { clutch: Some(1.0), ..rest }, DT);
    }
    let mut trace = vec![sample(0.0, &car, &rest, &out)];
    let shift = validation::upshift_rpm(def);
    let mut t = DT;
    while car.body_velocity().x * 3.6 < 100.0 && t < 15.0 {
        let c = Controls { throttle: 1.0, ..Default::default() };
        let out = car.step(&c, DT);
        if out.drivetrain.rpm > shift {
            car.shift_up();
        }
        trace.push(sample(t, &car, &c, &out));
        t += DT;
    }
    trace
}

pub fn tire_curves(def: &CarDefinition) -> Option<TireCurves> {
    let tires = [TuningTire::from_tire(&def.front_tire), TuningTire::from_tire(&def.rear_tire)];
    let brushes = [tires[0].brush?, tires[1].brush?];
    let statics = [def.static_load(true), def.static_load(false)];
    let nearest = |list: &[LoadTarget], fz: f64| list.iter().min_by(|a, b| (a.load - fz).abs().total_cmp(&(b.load - fz).abs())).cloned();
    let target = |k: usize, lateral: bool| tires[k].targets.as_ref().and_then(|t| nearest(if lateral { &t.peak_mu_y } else { &t.peak_mu_x }, statics[k]));
    let targets_mu_y = [target(0, true), target(1, true)];
    let targets_mu_x = [target(0, false), target(1, false)];
    let load_of = |k: usize, t: &Option<LoadTarget>| t.as_ref().map_or(statics[k], |t| t.load);
    let lateral_loads = [load_of(0, &targets_mu_y[0]), load_of(1, &targets_mu_y[1])];
    let longitudinal_loads = [load_of(0, &targets_mu_x[0]), load_of(1, &targets_mu_x[1])];
    let mu = |k: usize, fz: f64, kappa: f64, alpha: f64| {
        let b = &brushes[k];
        let f = b.steady_state(fz, tires[k].half_length(b, fz), kappa, alpha, 1.0).forces;
        [f.fx / fz, f.fy / fz]
    };
    let n = TIRE_SWEEP_POINTS - 1;
    let lateral = (0..=n)
        .map(|i| {
            let deg = 15.0 * i as f64 / n as f64;
            let a = deg.to_radians();
            TirePoint { slip: deg, mu_front: mu(0, lateral_loads[0], 0.0, a)[1], mu_rear: mu(1, lateral_loads[1], 0.0, a)[1] }
        })
        .collect();
    let longitudinal = (0..=n)
        .map(|i| {
            let pct = -40.0 + 80.0 * i as f64 / n as f64;
            TirePoint { slip: pct, mu_front: mu(0, longitudinal_loads[0], pct / 100.0, 0.0)[0], mu_rear: mu(1, longitudinal_loads[1], pct / 100.0, 0.0)[0] }
        })
        .collect();
    let peak = |k: usize, fz: f64, lateral: bool| targets::brush_peak(&tires[k], &brushes[k], fz, lateral).1 / fz;
    Some(TireCurves {
        lateral,
        longitudinal,
        static_loads: statics,
        lateral_loads,
        longitudinal_loads,
        peak_mu_y: [peak(0, lateral_loads[0], true), peak(1, lateral_loads[1], true)],
        peak_mu_x: [peak(0, longitudinal_loads[0], false), peak(1, longitudinal_loads[1], false)],
        targets_mu_y,
        targets_mu_x,
    })
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BandFile {
    pub car: String,
    #[serde(default)]
    pub from_validation: Vec<String>,
    #[serde(default)]
    pub band: Vec<Band>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Band {
    pub metric: String,
    pub range: [f64; 2],
    pub basis: String,
    pub source: String,
}

pub const BASES: [&str; 5] = ["reg", "pub", "inf", "est", "feel"];

impl BandFile {
    pub fn load(data_dir: &Path, car_file: &str) -> Result<Option<Self>, String> {
        let path = data_dir.join("targets").join("manoeuvres").join(format!("{}.toml", crate::params::car_id(car_file)));
        if !path.exists() {
            return Ok(None);
        }
        let text = fs::read_to_string(&path).map_err(|e| format!("reading {}: {e}", path.display()))?;
        let file: Self = toml::from_str(&text).map_err(|e| format!("{}: {e}", path.display()))?;
        if file.car.replace('\\', "/") != car_file.replace('\\', "/") {
            return Err(format!("{} is for {}, not {car_file}", path.display(), file.car));
        }
        Ok(Some(file))
    }

    pub fn bands(&self, targets: &[validation::Target]) -> Result<Vec<Band>, String> {
        let mut out = Vec::new();
        for key in &self.from_validation {
            let t = targets
                .iter()
                .find(|t| validation_key(t.key) == Some(key.as_str()))
                .ok_or_else(|| format!("from_validation: {key:?} is not a validation target"))?;
            out.push(Band { metric: key.clone(), range: [t.min, t.max], basis: t.basis.label().into(), source: format!("validation target: {}", t.source) });
        }
        for b in &self.band {
            if !BASES.contains(&b.basis.as_str()) {
                return Err(format!("{}: basis {:?} is none of {BASES:?}", b.metric, b.basis));
            }
            if b.source.trim().is_empty() || b.range[0] > b.range[1] {
                return Err(format!("{}: a band needs a source and range [low, high]", b.metric));
            }
            if out.iter().any(|o| o.metric == b.metric) {
                return Err(format!("{}: two bands", b.metric));
            }
            out.push(b.clone());
        }
        Ok(out)
    }
}

pub fn validation_key(m: Metric) -> Option<&'static str> {
    match m {
        Metric::ThresholdBraking100 => Some("braking.distance_100"),
        Metric::ThresholdDecel => Some("braking.mean_decel"),
        Metric::ZeroTo100 => Some("acceleration.zero_to_100"),
        Metric::MaxLateral => Some("steady.max_lateral"),
        Metric::UndersteerGradient => Some("steady.understeer_gradient"),
        _ => None,
    }
}

#[derive(Debug, Clone)]
pub struct Check {
    pub value: Value,
    pub band: Option<Band>,
}

impl Check {
    pub fn passes(&self) -> bool {
        self.band.as_ref().is_none_or(|b| (b.range[0]..=b.range[1]).contains(&self.value.value))
    }
}

pub fn tire_bands(t: &TireCurves) -> Vec<Band> {
    let band = |metric: &str, target: &Option<LoadTarget>| {
        target.as_ref().map(|g| Band {
            metric: metric.into(),
            range: [g.value - g.tolerance, g.value + g.tolerance],
            basis: "est".into(),
            source: format!("the tire file's target at {:.0} N: {}", g.load, g.source),
        })
    };
    [
        band("tire.front_peak_mu_y", &t.targets_mu_y[0]),
        band("tire.rear_peak_mu_y", &t.targets_mu_y[1]),
        band("tire.front_peak_mu_x", &t.targets_mu_x[0]),
        band("tire.rear_peak_mu_x", &t.targets_mu_x[1]),
    ]
    .into_iter()
    .flatten()
    .collect()
}

pub fn all_bands(suite: &Suite, file: &BandFile, targets: &[validation::Target]) -> Result<Vec<Band>, String> {
    let mut bands = file.bands(targets)?;
    if let Some(t) = &suite.tires {
        bands.extend(tire_bands(t).into_iter().filter(|b| !bands.iter().any(|o| o.metric == b.metric)).collect::<Vec<_>>());
    }
    Ok(bands)
}

pub fn check(suite: &Suite, bands: &[Band]) -> Result<Vec<Check>, String> {
    if let Some(b) = bands.iter().find(|b| suite.value(&b.metric).is_none()) {
        return Err(format!("band for {:?}, which the suite does not measure", b.metric));
    }
    Ok(suite.values.iter().map(|v| Check { value: v.clone(), band: bands.iter().find(|b| b.metric == v.key).cloned() }).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn data() -> std::path::PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    #[test]
    fn the_ff1600_suite_repeats_bit_for_bit_and_stays_in_its_bands() {
        let def = CarDefinition::load(&data(), "cars/ff1600_placeholder.toml").expect("car data");
        let (a, b) = (run(&def), run(&def));
        assert!(a == b, "two runs of the suite differ");
        let file = BandFile::load(&data(), "cars/ff1600_placeholder.toml").expect("band file").expect("the FF1600 has a band file");
        let targets = validation::car_targets(&data(), "cars/ff1600_placeholder.toml").expect("targets").expect("the FF1600 has targets");
        let checks = check(&a, &all_bands(&a, &file, &targets).expect("bands")).expect("every band is measured");
        let failed: Vec<String> = checks
            .iter()
            .filter(|c| !c.passes())
            .map(|c| format!("{} = {:.3} {} outside {:?}", c.value.key, c.value.value, c.value.unit, c.band.as_ref().map(|b| b.range)))
            .collect();
        assert!(failed.is_empty(), "{failed:#?}");
        assert!(a.values.iter().all(|v| v.value.is_finite()), "{:#?}", a.values);
    }

    #[test]
    fn the_slope_of_a_line_is_its_gradient() {
        let s = slope((0..10).map(|i| (f64::from(i), 3.0 * f64::from(i) - 2.0)));
        assert!((s - 3.0).abs() < 1e-12);
        assert!(slope([(1.0, 1.0)].into_iter()).is_nan());
    }

    #[test]
    fn a_band_file_rejects_an_unknown_basis_and_a_duplicate() {
        let targets = validation::car_targets(&data(), "cars/ff1600_placeholder.toml").expect("targets").expect("the FF1600 has targets");
        let bad = |extra: &str| toml::from_str::<BandFile>(&format!("car = \"x\"\n{extra}")).expect("parses").bands(&targets);
        assert!(bad("[[band]]\nmetric = \"a\"\nrange = [0.0, 1.0]\nbasis = \"guess\"\nsource = \"s\"").is_err());
        assert!(bad("[[band]]\nmetric = \"a\"\nrange = [0.0, 1.0]\nbasis = \"est\"\nsource = \"s\"\n[[band]]\nmetric = \"a\"\nrange = [0.0, 1.0]\nbasis = \"est\"\nsource = \"s\"").is_err());
        assert!(bad("from_validation = [\"mass\"]").is_err());
        assert_eq!(bad("from_validation = [\"braking.distance_100\"]").expect("ok").len(), 1);
    }
}
