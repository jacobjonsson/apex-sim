#![deny(clippy::disallowed_methods)]
use apex_core::fmath::PortableMath;
mod end_stop;
mod signal;
mod suite;
mod track;
mod virtual_wheel;

use apex_core::rig_summary::RigSummary;
use apex_core::telemetry::{Channel, Recorder};
use apex_platform::ffb_policy::RimScale;
use apex_tire::thermal::ZERO_CELSIUS;
use apex_tire::{Ambient, Tire};
use apex_vehicle::car::{FL, FR};
use apex_vehicle::steering::ColumnParams;
use apex_core::math::Vec3;
use apex_vehicle::{AeroOutput, Car, CarDefinition, CarOutput, Controls};
use std::error::Error;
use std::fs::{self, File};
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::{Arc, Mutex};

type AnyResult<T> = Result<T, Box<dyn Error>>;

const DEFAULT_SESSION: &str = "out/drive/session.csv";
const DEFAULT_CAR: &str = "cars/ff1600_placeholder.toml";
const DT: f64 = 1e-3;
const SPEED_BANDS: [(f64, f64); 5] = [(0.0, 2.0), (2.0, 10.0), (10.0, 30.0), (30.0, 60.0), (60.0, 400.0)];

const OLD_DAMPING: f64 = 0.015 * 12.0 / 0.5;
const OLD_VELOCITY_TAU: f64 = 0.010;
const FFB_VELOCITY_TAU: f64 = 0.003;

#[derive(Debug, PartialEq)]
struct Inputs {
    time: Vec<f64>,
    steering_deg: Vec<f64>,
    throttle: Vec<f64>,
    brake: Vec<f64>,
    logged: Option<Logged>,
}

#[derive(Debug, PartialEq, Default)]
struct Logged {
    rack: Vec<f64>,
    assist: Vec<f64>,
    driver: Vec<f64>,
}

impl Logged {
    fn summary(&self) -> (f64, f64, f64, f64) {
        let n = self.rack.len().max(1) as f64;
        let mean = |v: &[f64]| v.iter().map(|x| x.abs()).sum::<f64>() / n;
        (mean(&self.rack), mean(&self.assist), mean(&self.driver), self.rack.iter().fold(0.0f64, |m, x| m.max(x.abs())))
    }
}

fn load_inputs(path: &Path) -> AnyResult<Inputs> {
    let text = fs::read_to_string(path).map_err(|e| format!("reading {}: {e}", path.display()))?;
    let mut lines = text.lines();
    let header: Vec<&str> = lines.next().ok_or("empty session file")?.split(',').collect();
    let col = |name: &str| {
        header.iter().position(|h| h.split(" [").next().is_some_and(|n| n.trim() == name)).ok_or(format!("no column {name}"))
    };
    let (t, s, th, b) = (col("time")?, col("steering_wheel")?, col("throttle")?, col("brake")?);
    let torques = col("rack_torque").ok().zip(col("assist_torque").ok()).zip(col("steering_torque").ok());
    let need = t.max(s).max(th).max(b).max(torques.map_or(0, |((r, a), d)| r.max(a).max(d)));
    let mut inp = Inputs { time: vec![], steering_deg: vec![], throttle: vec![], brake: vec![], logged: torques.map(|_| Logged::default()) };
    for line in lines {
        let v: Vec<f64> = line.split(',').map(|x| x.trim().parse().unwrap_or(0.0)).collect();
        if v.len() <= need {
            continue;
        }
        inp.time.push(v[t]);
        inp.steering_deg.push(v[s]);
        inp.throttle.push(v[th]);
        inp.brake.push(v[b]);
        if let (Some(l), Some(((r, a), d))) = (&mut inp.logged, torques) {
            l.rack.push(v[r]);
            l.assist.push(v[a]);
            l.driver.push(v[d]);
        }
    }
    if inp.time.is_empty() {
        return Err(format!("{}: no rows", path.display()).into());
    }
    Ok(inp)
}

fn sample(time: &[f64], values: &[f64], t: f64, hint: &mut usize) -> f64 {
    while *hint + 1 < time.len() && time[*hint + 1] < t {
        *hint += 1;
    }
    let i = *hint;
    if i + 1 >= time.len() {
        return values[values.len() - 1];
    }
    let span = time[i + 1] - time[i];
    let a = if span > 0.0 { ((t - time[i]) / span).clamp(0.0, 1.0) } else { 0.0 };
    values[i] + a * (values[i + 1] - values[i])
}

#[derive(Debug, Clone, Copy)]
struct Losses {
    column: ColumnParams,
    velocity_tau: f64,
    cold_tires: Option<f64>,
    thermal_grip: bool,
}

impl Losses {
    fn old() -> Self {
        let column = ColumnParams { inertia: 0.0, friction: 0.0, damping: OLD_DAMPING, friction_speed: 1.0 };
        Self { column, velocity_tau: OLD_VELOCITY_TAU, cold_tires: None, thermal_grip: true }
    }

    fn new(def: &CarDefinition) -> Self {
        Self { column: def.params.steering.felt_column(), velocity_tau: FFB_VELOCITY_TAU, cold_tires: None, thermal_grip: true }
    }
}

fn variant(def: &CarDefinition, name: &str, ambient_c: f64) -> AnyResult<(CarDefinition, Losses)> {
    let mut def = def.clone();
    let losses = match name {
        "new" => Losses::new(&def),
        "old" => {
            let s = &mut def.params.steering;
            (s.caster_deg, s.kpi_deg, s.scrub_radius) = (0.0, 0.0, 0.0);
            (s.rack_travel_per_rev, s.stiffness) = (None, None);
            Losses::old()
        }
        "no-bore" => {
            let mut t: Tire = (*def.front_tire).clone();
            t.structure.patch_radius = 1e-9;
            def.front_tire = Arc::new(t);
            Losses::new(&def)
        }
        "cold" => Losses { cold_tires: Some(ambient_c), ..Losses::new(&def) },
        "no-thermal" => Losses { thermal_grip: false, ..Losses::new(&def) },
        other => return Err(format!("unknown variant {other:?}").into()),
    };
    Ok((def, losses))
}

#[derive(Debug, Default, Clone, Copy)]
struct Sources {
    aligning: f64,
    lateral: f64,
    long: f64,
    vertical: f64,
    bore: f64,
}

fn sources(car: &Car, out: &CarOutput) -> Sources {
    let mut s = Sources::default();
    for i in [FL, FR] {
        let (c, w) = (&out.corners[i], &out.corners[i].wheel);
        let Some(axis) = car.kingpin(i) else { continue };
        let n = c.normal;
        let steered = axis.steer(axis.solve(c.steer_angle).0).on_ground(c.surface_normal);
        let ((ss, cs), (sc, cc)) = (c.steer_angle.psin_cos(), steered.camber.psin_cos());
        let hx = Vec3::new(-ss * cc, cs * cc, -sc).cross(n).try_normalize().unwrap_or(Vec3::X);
        let hy = n.cross(hx);
        let m = |fx: f64, fy: f64, fz: f64, mz: f64| axis.moment_of(&steered, hx * fx + hy * fy + n * fz, n, mz) * c.kingpin_gear;
        s.aligning += m(0.0, 0.0, 0.0, w.forces.mz - w.bore_torque);
        s.bore += m(0.0, 0.0, 0.0, w.bore_torque);
        s.lateral += m(0.0, w.forces.fy, 0.0, 0.0);
        let lever = c.half_shaft.map_or_else(|| axis.drive_lever(&steered), |h| h.lever);
        let shaft = out.drivetrain.wheel_torques[i] * lever * c.kingpin_gear;
        s.long += m(w.forces.fx, 0.0, 0.0, 0.0) + shaft;
        s.vertical += m(0.0, 0.0, c.fz, 0.0);
    }
    s
}

#[derive(Default, Clone, Copy)]
struct Band {
    n: usize,
    felt: f64,
    rack: f64,
    s: [f64; 6],
    peak: f64,
}

struct Replay {
    felt: Vec<f64>,
    bands: [Band; SPEED_BANDS.len()],
}

fn replay(inputs: &Inputs, def: &CarDefinition, losses: Losses, name: &str, out_dir: &Path) -> AnyResult<Replay> {
    let mut car = Car::new(def.clone());
    car.set_thermal_grip(losses.thermal_grip);
    if let Some(c) = losses.cold_tires {
        car.set_ambient(Ambient::from_celsius(c, c + 5.0));
        car.set_tire_temperatures(c + ZERO_CELSIUS);
        car.set_brake_temperatures(c + ZERO_CELSIUS);
    }
    let mut bands = [Band::default(); SPEED_BANDS.len()];
    let mut channels = vec![
        Channel::new("time", "s"),
        Channel::new("speed", "km/h"),
        Channel::new("steering_wheel", "deg"),
        Channel::new("felt", "N m"),
        Channel::new("rack", "N m"),
        Channel::new("aligning", "N m"),
        Channel::new("lateral", "N m"),
        Channel::new("long", "N m"),
        Channel::new("vertical", "N m"),
        Channel::new("bore", "N m"),
        Channel::new("column", "N m"),
    ];
    channels.extend(AeroOutput::telemetry_channels());
    channels.push(Channel::new("assist", "N m"));
    channels.push(Channel::new("driver", "N m"));
    let mut rec = Recorder::new(channels);
    let mut row = Vec::with_capacity(rec.channels().len());
    let end = *inputs.time.last().ok_or("no samples")?;
    let (mut h1, mut h2, mut h3) = (0, 0, 0);
    let mut t = inputs.time[0];
    let mut step = 0u64;
    let mut prev_sw: Option<f64> = None;
    let mut omega = 0.0;
    let mut felt_series = Vec::new();
    let (mut lowest, mut most) = ([f64::INFINITY; 2], [0.0f64; 2]);
    while t < end {
        let c = Controls {
            steering_wheel_angle: sample(&inputs.time, &inputs.steering_deg, t, &mut h1).to_radians(),
            throttle: sample(&inputs.time, &inputs.throttle, t, &mut h2),
            brake: sample(&inputs.time, &inputs.brake, t, &mut h3),
            clutch: None,
        };
        let raw = prev_sw.map_or(0.0, |p| (c.steering_wheel_angle - p) / DT);
        prev_sw = Some(c.steering_wheel_angle);
        omega += (raw - omega) * (1.0 - (-DT / losses.velocity_tau).pexp());
        let column = losses.column.torque(omega);

        let out = car.step(&c, DT);
        let s = sources(&car, &out);
        let felt = out.steering_torque + column;
        felt_series.push(felt);
        for i in 0..2 {
            lowest[i] = lowest[i].min(out.aero.attitude.ride_height[i]);
            most[i] = most[i].max(out.aero.downforce[i]);
        }
        let speed = car.body_velocity().x * 3.6;
        if let Some(b) = SPEED_BANDS.iter().position(|(lo, hi)| speed.abs() >= *lo && speed.abs() < *hi) {
            let band = &mut bands[b];
            band.n += 1;
            band.felt += felt.abs();
            band.rack += out.rack_torque.abs();
            for (acc, v) in band.s.iter_mut().zip([s.aligning, s.lateral, s.long, s.vertical, s.bore, column]) {
                *acc += v.abs();
            }
            band.peak = band.peak.max(felt.abs());
        }
        if step.is_multiple_of(10) {
            row.clear();
            row.extend([
                t,
                speed,
                c.steering_wheel_angle.to_degrees(),
                felt,
                out.rack_torque,
                s.aligning,
                s.lateral,
                s.long,
                s.vertical,
                s.bore,
                column,
            ]);
            row.extend(out.aero.telemetry_row());
            row.extend([out.assist_torque, out.steering_torque]);
            rec.record(&row);
        }
        step += 1;
        t += DT;
    }

    println!("variant {name}: mean |torque at the steering wheel| by speed, and its sources (N m)");
    println!(
        "  {:>11} {:>6} {:>6} {:>6} {:>8} {:>7} {:>6} {:>8} {:>6} {:>7} {:>6}",
        "speed", "share", "felt", "rack", "aligning", "lateral", "long", "vertical", "bore", "column", "peak"
    );
    let all: usize = bands.iter().map(|b| b.n).sum();
    for ((lo, hi), b) in SPEED_BANDS.iter().zip(&bands) {
        if b.n == 0 {
            continue;
        }
        let n = b.n as f64;
        let [a, l, x, v, bo, co] = b.s.map(|v| v / n);
        println!(
            "  {lo:>4.0}-{hi:<3.0}km/h {:>5.0}% {:>6.2} {:>6.2} {a:>8.2} {l:>7.2} {x:>6.2} {v:>8.2} {bo:>6.2} {co:>7.3} {:>6.2}",
            100.0 * n / all as f64,
            b.felt / n,
            b.rack / n,
            b.peak
        );
    }
    if def.params.aero.map.is_some() {
        println!("  aero: lowest ride height {:.1} / {:.1} mm front / rear", lowest[0] * 1e3, lowest[1] * 1e3);
    }
    if def.params.aero.downforce_area() > 0.0 {
        println!("  aero: most downforce {:.0} / {:.0} N front / rear", most[0], most[1]);
    }
    fs::create_dir_all(out_dir)?;
    rec.write_csv(BufWriter::new(File::create(out_dir.join(format!("{name}.csv")))?))?;
    Ok(Replay { felt: felt_series, bands })
}

fn compare(old: &Replay, new: &Replay, a: &str, b: &str) {
    let n = old.felt.len().min(new.felt.len());
    let rms = |v: &mut dyn Iterator<Item = f64>| {
        let (s, c) = v.fold((0.0, 0usize), |(s, c), x| (s + x * x, c + 1));
        (s / c.max(1) as f64).sqrt()
    };
    let diff = rms(&mut (0..n).map(|i| new.felt[i] - old.felt[i]));
    let old_rms = rms(&mut old.felt[..n].iter().copied());
    println!("{b} vs {a}, torque felt at the steering wheel (N m):");
    println!("  rms {a} {old_rms:.2}, rms difference {diff:.2} (open loop: the paths drift apart)");
    let h = |x: &str, y: &str| format!("{x} {y}");
    let w = [h(a, "column"), h(b, "column")].iter().map(String::len).max().unwrap_or(0).max(9);
    println!(
        "  {:>11} {:>w$} {:>w$} {:>w$} {:>w$} {:>w$} {:>w$}",
        "speed",
        h(a, "felt"),
        h(b, "felt"),
        h(a, "column"),
        h(b, "column"),
        h(a, "peak"),
        h(b, "peak")
    );
    for ((lo, hi), (o, n)) in SPEED_BANDS.iter().zip(old.bands.iter().zip(&new.bands)) {
        if o.n == 0 || n.n == 0 {
            continue;
        }
        let (on, nn) = (o.n as f64, n.n as f64);
        println!(
            "  {lo:>4.0}-{hi:<3.0}km/h {:>w$.2} {:>w$.2} {:>w$.3} {:>w$.3} {:>w$.2} {:>w$.2}",
            o.felt / on,
            n.felt / nn,
            o.s[5] / on,
            n.s[5] / nn,
            o.peak,
            n.peak
        );
    }
}

#[derive(Debug, Clone, Copy)]
struct HandsOff {
    speed: f64,
    release: f64,
    rim_inertia: f64,
    gain: f64,
    physics_delay_ms: usize,
    ffb_delay_ms: usize,
    physics_hz: f64,
}

const PHYSICS_DELAY_MS: usize = 12;
const FFB_DELAY_MS: usize = 2;

#[derive(Debug, Clone, Copy)]
enum Placement {
    None,
    Physics(Losses),
    Ffb(Losses),
}

#[derive(Debug, Clone, Copy)]
struct Release {
    crossings: usize,
    overshoot: f64,
    settle: Option<f64>,
    residual: f64,
}

fn hands_off(def: &CarDefinition, rig: HandsOff, placement: Placement) -> Release {
    let mut car = Car::new(def.clone());
    car.set_speed(rig.speed);
    let (hold, after) = (2.0, 4.0);
    let steps = ((hold + after) / DT) as usize;
    let delay = |p: &Placement| match p {
        Placement::Physics(_) => rig.physics_delay_ms,
        _ => rig.ffb_delay_ms,
    };
    let mut rack = vec![0.0; rig.physics_delay_ms];
    let mut loss = vec![0.0; delay(&placement)];
    let (mut angle, mut speed) = (rig.release, 0.0);
    let (mut prev, mut omega) = (angle, 0.0);
    let mut history = Vec::new();
    let (physics_dt, mut physics_t, mut held) = (1.0 / rig.physics_hz, 0.0, 0.0);
    for k in 0..steps {
        if physics_t <= k as f64 * DT + 1e-9 {
            let err = rig.speed - car.body_velocity().x;
            let c = Controls { steering_wheel_angle: angle, throttle: (0.5 * err).clamp(0.0, 1.0), brake: 0.0, clutch: None };
            held = car.step(&c, physics_dt).steering_torque;
            physics_t += physics_dt;
        }
        rack.push(held);
        let losses = match placement {
            Placement::None => None,
            Placement::Physics(l) | Placement::Ffb(l) => Some(l),
        };
        if let Some(l) = losses {
            omega += ((angle - prev) / DT - omega) * (1.0 - (-DT / l.velocity_tau).pexp());
            loss.push(l.column.torque(omega));
        } else {
            loss.push(0.0);
        }
        prev = angle;
        let torque = rig.gain * (rack[k] + loss[k]);
        if k as f64 * DT >= hold {
            for _ in 0..10 {
                speed += torque / rig.rim_inertia * (DT / 10.0);
                angle += speed * (DT / 10.0);
            }
            history.push(angle);
        }
    }
    let mut crossings = 0;
    let mut overshoot: f64 = 0.0;
    let mut side = rig.release.signum();
    for &a in &history {
        if a.abs() > 0.5f64.to_radians() && a.signum() != side {
            crossings += 1;
            side = a.signum();
        }
        if a.signum() != rig.release.signum() {
            overshoot = overshoot.max(a.abs());
        }
    }
    let settle_index = history.iter().rposition(|a| a.abs() > 1f64.to_radians()).map_or(0, |i| i + 1);
    let settle = (settle_index < history.len()).then_some(settle_index as f64 * DT);
    let last = &history[history.len() - (1.0 / DT) as usize..];
    let (lo, hi) = last.iter().fold((f64::MAX, f64::MIN), |(lo, hi), &a| (lo.min(a), hi.max(a)));
    Release { crossings, overshoot: overshoot.to_degrees(), settle, residual: (hi - lo).to_degrees() }
}

fn spin_down(rig: HandsOff, placement: Placement) -> usize {
    let (losses, delay) = match placement {
        Placement::None => return 0,
        Placement::Physics(l) => (l, rig.physics_delay_ms),
        Placement::Ffb(l) => (l, rig.ffb_delay_ms),
    };
    let mut pipeline = vec![0.0; delay];
    let (mut angle, mut speed, mut prev, mut omega) = (0.0, 3.0, 0.0, 3.0);
    let mut reversals = 0;
    let mut last_sign = 1.0;
    for k in 0..3000 {
        omega += ((angle - prev) / DT - omega) * (1.0 - (-DT / losses.velocity_tau).pexp());
        prev = angle;
        pipeline.push(rig.gain * losses.column.torque(omega));
        for _ in 0..10 {
            speed += pipeline[k] / rig.rim_inertia * (DT / 10.0);
            angle += speed * (DT / 10.0);
        }
        if speed.abs() > 0.02 && speed.signum() != last_sign {
            reversals += 1;
            last_sign = speed.signum();
        }
    }
    reversals
}

fn run_hands_off(def: &CarDefinition, rig: HandsOff) {
    println!(
        "hands-off release from {:.0} deg at {:.0} km/h: rim {:.3} kg m^2, gain {}, physics at {:.0} Hz, delay {} ms, FFB thread {} ms",
        rig.release.to_degrees(),
        rig.speed * 3.6,
        rig.rim_inertia,
        rig.gain,
        rig.physics_hz,
        rig.physics_delay_ms,
        rig.ffb_delay_ms
    );
    println!("  {:<44} {:>9} {:>10} {:>9} {:>10}", "column losses", "crossings", "overshoot", "settle", "residual");
    let new = Losses::new(def);
    let rows = [
        ("none", Placement::None),
        ("old: ffb_damping stand-in, physics loop", Placement::Physics(Losses::old())),
        ("new column model, in the physics loop", Placement::Physics(Losses { velocity_tau: OLD_VELOCITY_TAU, ..new })),
        ("new column model, on the FFB thread", Placement::Ffb(new)),
    ];
    for ((name, p), key) in rows.into_iter().zip(["none", "old_physics", "physics", "ffb_thread"]) {
        let r = hands_off(def, rig, p);
        metric(format!("hands_off.{key}.crossings"), "count", r.crossings as f64);
        metric(format!("hands_off.{key}.overshoot"), "deg", r.overshoot);
        metric(format!("hands_off.{key}.settle"), "s", r.settle.unwrap_or(f64::NAN));
        metric(format!("hands_off.{key}.residual"), "deg", r.residual);
        let settle = r.settle.map_or("never".to_string(), |s| format!("{s:.2} s"));
        println!(
            "  {name:<44} {:>9} {:>8.1} deg {settle:>9} {:>6.2} deg",
            r.crossings, r.overshoot, r.residual
        );
    }
    println!("\nrim alone flicked at 3 rad/s, column losses only: reversals before it stops");
    println!("  {:<44} {:>9} {:>9}", "friction_speed (rad/s)", "physics", "FFB");
    for fs in [new.column.friction_speed, 0.1, 0.05] {
        let l = Losses { column: ColumnParams { friction_speed: fs, ..new.column }, ..new };
        let physics = spin_down(rig, Placement::Physics(Losses { velocity_tau: OLD_VELOCITY_TAU, ..l }));
        let ffb = spin_down(rig, Placement::Ffb(l));
        metric(format!("hands_off.flick_fs_{fs}.reversals_physics"), "count", physics as f64);
        metric(format!("hands_off.flick_fs_{fs}.reversals_ffb_thread"), "count", ffb as f64);
        println!("  {fs:<44} {physics:>9} {ffb:>9}");
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct ParkingSample {
    rack: f64,
    s: Sources,
    assist: f64,
    front_rise: f64,
    roll: f64,
}

type Sweep = Vec<(f64, ParkingSample)>;

fn parking_sweep(def: &CarDefinition, rate: f64, brake: f64) -> (Sweep, Sweep, Car) {
    let mut car = Car::new(def.clone());
    let s = &def.params.steering;
    let lock = s.lock();
    let ramp = lock / rate;
    let (settle, pause) = (1.0, 0.5);
    let angle = |t: f64| {
        let t = t - settle;
        if t < 0.0 {
            0.0
        } else if t < ramp {
            rate * t
        } else if t < ramp + pause {
            lock
        } else if t < 3.0 * ramp + pause {
            lock - rate * (t - ramp - pause)
        } else if t < 3.0 * ramp + 2.0 * pause {
            -lock
        } else {
            (-lock + rate * (t - 3.0 * ramp - 2.0 * pause)).min(0.0)
        }
    };
    let g = &def.params.geometry;
    let front_axle = Vec3::new(g.wheelbase * (1.0 - def.params.mass.weight_front), 0.0, -def.params.mass.cg_height);
    let mut start = None;
    let (mut out_ramp, mut back) = (Vec::new(), Vec::new());
    let end = settle + 4.0 * ramp + 2.0 * pause + 1.0;
    let mut t = 0.0;
    while t < end {
        let sw = angle(t);
        let out = car.step(&Controls { steering_wheel_angle: sw, brake, ..Default::default() }, DT);
        let pose = car.pose();
        let z = pose.transform_point(front_axle).z;
        let z0 = if t < settle { z } else { *start.get_or_insert(z) };
        let side = pose.rotation.rotate(Vec3::Y);
        let sample = ParkingSample {
            rack: out.steering_torque,
            s: sources(&car, &out),
            assist: out.assist_torque,
            front_rise: (z - z0) * 1e3,
            roll: side.z.pasin().to_degrees(),
        };
        let u = t - settle;
        if (0.0..ramp).contains(&u) {
            out_ramp.push((sw, sample));
        } else if (ramp + pause..2.0 * ramp + pause).contains(&u) {
            back.push((sw, sample));
        }
        t += DT;
    }
    (out_ramp, back, car)
}

fn run_parking(def: &CarDefinition, rate_deg_s: f64, brake: f64) {
    let rate = rate_deg_s.to_radians();
    let (out_ramp, back, car) = parking_sweep(def, rate, brake);
    let column = def.params.steering.felt_column().torque(rate);
    metric("parking.peak_out", "N m", out_ramp.iter().map(|(_, x)| x.rack.abs()).fold(0.0, f64::max));
    metric("parking.column_losses", "N m", column.abs());
    let s = &def.params.steering;
    let lock_deg = s.lock().to_degrees();
    println!(
        "parking: at rest, brake pedal {brake}, wheel turned at {rate_deg_s:.0} deg/s to {lock_deg:.0} deg (left) and back; column losses {:.2} N m on top",
        column.abs()
    );
    println!("  rack torque at the steering wheel (N m, + = towards left), turning out | coming back; centring = mean, hysteresis = half the difference");
    let assisted = s.assist.is_some();
    if assisted {
        println!("  power steering (APE-265): out and back are the driver's share; the sources are the rack's, and so is \"rack out\" at the end");
    }
    println!(
        "  {:>5} {:>7} {:>7} {:>9} {:>10} | {:>8} {:>6} {:>8} | {:>9} {:>8}{}",
        "deg",
        "out",
        "back",
        "centring",
        "hysteresis",
        "vertical",
        "bore",
        "lat+long",
        "rise mm",
        "roll deg",
        if assisted { format!(" | {:>8}", "rack out") } else { String::new() }
    );
    let at = |v: &Sweep, deg: f64| {
        v.iter().min_by(|a, b| (a.0 - deg.to_radians()).abs().total_cmp(&(b.0 - deg.to_radians()).abs())).map(|x| x.1)
    };
    let step = if lock_deg > 150.0 { 25.0 } else { 15.0 };
    let mut deg = 0.0;
    while deg <= lock_deg + 1e-9 {
        if let (Some(o), Some(b)) = (at(&out_ramp, deg), at(&back, deg)) {
            if [25.0, 100.0, 175.0].contains(&deg) {
                metric(format!("parking.deg_{deg:.0}.out"), "N m", o.rack);
                metric(format!("parking.deg_{deg:.0}.back"), "N m", b.rack);
                metric(format!("parking.deg_{deg:.0}.hysteresis"), "N m", 0.5 * (o.rack - b.rack));
                metric(format!("parking.deg_{deg:.0}.bore"), "N m", o.s.bore);
                metric(format!("parking.deg_{deg:.0}.front_rise"), "mm", o.front_rise);
            }
            println!(
                "  {deg:>5.0} {:>7.2} {:>7.2} {:>9.2} {:>10.2} | {:>8.2} {:>6.2} {:>8.2} | {:>9.2} {:>8.3}{}",
                o.rack,
                b.rack,
                0.5 * (o.rack + b.rack),
                0.5 * (o.rack - b.rack),
                o.s.vertical,
                o.s.bore,
                o.s.lateral + o.s.long,
                o.front_rise,
                o.roll,
                if assisted { format!(" | {:>8.2}", o.rack + o.assist) } else { String::new() }
            );
        }
        deg += step;
    }
    if let Some(k) = car.kingpin(FL) {
        println!("\n  front-left contact point vs road-wheel angle (kingpin geometry, at rest): mm, + = forward, left, up");
        println!("  {:>6} {:>8} {:>8} {:>8}", "deg", "x", "y", "z");
        let lock = s.max_wheel_angle_deg;
        for f in [-1.0, -0.5, -0.2, 0.0, 0.2, 0.5, 1.0] {
            let heading = (f * lock).to_radians();
            let c = k.steer(k.solve(heading).0).contact * 1e3;
            println!("  {:>6.1} {:>8.2} {:>8.2} {:>8.2}", f * lock, c.x, c.y, c.z);
        }
    }
}

fn run_lock_to_lock(def: &CarDefinition, rate_deg_s: f64, brake: f64, cycles: usize) {
    let mut car = Car::new(def.clone());
    let s = &def.params.steering;
    let lock = s.lock();
    let held = Controls { brake, ..Default::default() };
    for _ in 0..(2.0 / DT) as usize {
        car.step(&held, DT);
    }
    let start = car.state.position;
    let n = (lock / rate_deg_s.to_radians() / DT).round() as usize;
    println!("
lock to lock at rest, {cycles} cycles at {rate_deg_s:.0} deg/s, brake pedal {brake}");
    println!("  {:>5} {:>8} | {:>27} | {:>23}", "cycle", "moved mm", "wheel turning s (FL FR RL RR)", "tire / brake torque max");
    let mut capacity = [0.0; 4];
    for c in 1..=cycles {
        let before = car.state.position;
        let (mut slipping, mut asked) = ([0.0; 4], [0.0f64; 4]);
        let out_and_across = (0..3 * n).map(|k| if k < n { k as f64 / n as f64 } else { 2.0 - k as f64 / n as f64 });
        let back = (0..=n).map(|k| k as f64 / n as f64 - 1.0);
        for f in out_and_across.chain(back).chain(std::iter::repeat_n(0.0, (2.0 / DT) as usize)) {
            let out = car.step(&Controls { steering_wheel_angle: f * lock, ..held }, DT);
            for i in 0..4 {
                if car.wheel(i).omega() != 0.0 {
                    slipping[i] += DT;
                }
                let w = &out.corners[i];
                asked[i] = asked[i].max(w.wheel.forces.fx.abs() * w.wheel.loaded_radius);
                capacity[i] = w.brake.capacity;
            }
        }
        let ratio = std::array::from_fn::<String, 4, _>(|i| if capacity[i] > 0.0 { format!("{:.2}", asked[i] / capacity[i]) } else { "-".into() });
        println!(
            "  {c:>5} {:>8.3} | {:>6.2} {:>6.2} {:>6.2} {:>6.2} | {:>5} {:>5} {:>5} {:>5}",
            (car.state.position - before).length() * 1e3,
            slipping[0],
            slipping[1],
            slipping[2],
            slipping[3],
            ratio[0],
            ratio[1],
            ratio[2],
            ratio[3]
        );
    }
    let d = (car.state.position - start) * 1e3;
    println!("  net {:.3} mm forward, {:.3} left, {:.3} up; brake capacity {:.0} / {:.0} N m front / rear", d.x, d.y, d.z, capacity[0], capacity[2]);
}

static SUMMARY: Mutex<RigSummary> = Mutex::new(RigSummary { metrics: Vec::new() });

fn metric(name: impl Into<String>, unit: &str, value: f64) {
    if let Ok(mut s) = SUMMARY.lock() {
        s.add(name, unit, value);
    }
}

fn write_summary(path: &Path, mode: &str, car: &str) -> AnyResult<()> {
    let s = SUMMARY.lock().map(|s| s.clone()).unwrap_or_default();
    s.write(path, &format!("ffb-replay {mode}"), Some(car), None, &[])?;
    println!("summary: {}", path.display());
    Ok(())
}

fn main() -> ExitCode {
    match try_main() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("ffb-replay: {e}");
            ExitCode::FAILURE
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct SignalArgs {
    base_max_torque: f64,
    rotation_deg: f64,
    max_output: f64,
}

impl Default for SignalArgs {
    fn default() -> Self {
        Self { base_max_torque: 12.0, rotation_deg: 900.0, max_output: 1.0 }
    }
}

fn try_main() -> AnyResult<()> {
    let mut session = DEFAULT_SESSION.to_string();
    let mut car_file = DEFAULT_CAR.to_string();
    let mut variants = Vec::new();
    let mut rig = HandsOff {
        speed: 100.0 / 3.6,
        release: 10f64.to_radians(),
        rim_inertia: 0.04,
        gain: 0.5,
        physics_delay_ms: PHYSICS_DELAY_MS,
        ffb_delay_ms: FFB_DELAY_MS,
        physics_hz: 1000.0,
    };
    let mut geometry = "new".to_string();
    let (mut damping, mut friction) = (None, None);
    let mut hands_off_mode = false;
    let mut parking_mode = false;
    let mut parking_rate = 90.0;
    let mut parking_brake = 0.0;
    let mut parking_cycles = 0;
    let mut track_mode = false;
    let mut linear = false;
    let mut track_compare = track::Compare::Contact;
    let mut wetness = None;
    let mut track_arg = None;
    let mut max_offset = 7.0;
    let mut ambient_c = 20.0;
    let mut summary: Option<PathBuf> = None;
    let mut signal_mode = false;
    let mut end_stop_mode = false;
    let mut output_delay_ms = FFB_DELAY_MS;
    let mut position_delay_ms = 0;
    let mut lock_ramp_deg = None;
    let mut lock_damping_s = None;
    let mut session_given = false;
    let mut faults = Vec::new();
    let mut signal_rig = SignalArgs::default();
    let mut limits = signal::Limits::default();
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut value = |what: &str| -> AnyResult<f64> {
            Ok(args.next().ok_or(format!("{what} needs a value"))?.parse::<f64>()?)
        };
        match a.as_str() {
            "hands-off" => hands_off_mode = true,
            "signal" => signal_mode = true,
            "end-stop" => end_stop_mode = true,
            "--output-delay" => output_delay_ms = value("--output-delay")? as usize,
            "--lock-ramp" => lock_ramp_deg = Some(value("--lock-ramp")?),
            "--lock-damping" => lock_damping_s = Some(value("--lock-damping")?),
            "--position-delay" => position_delay_ms = value("--position-delay")? as usize,
            "--inject" => faults.push(virtual_wheel::Fault::parse(&args.next().ok_or("--inject needs KIND@SECONDS")?)?),
            "--base" => signal_rig.base_max_torque = value("--base")?,
            "--rotation" => signal_rig.rotation_deg = value("--rotation")?,
            "--max-output" => signal_rig.max_output = value("--max-output")?,
            "--step-limit" => limits.step = value("--step-limit")?,
            "--osc-limit" => limits.oscillation_amplitude = value("--osc-limit")?,
            "--summary" => summary = Some(PathBuf::from(args.next().ok_or("--summary needs a file")?)),
            "parking" => parking_mode = true,
            "--rate" => parking_rate = value("--rate")?,
            "--brake" => parking_brake = value("--brake")?,
            "--cycles" => parking_cycles = value("--cycles")? as usize,
            "track" => track_mode = true,
            "--linear" => linear = true,
            "--suspension" => track_compare = track::Compare::Suspension,
            "--lines" => track_compare = track::Compare::Lines,
            "--wet" => wetness = Some(value("--wet")?),
            "--track" => track_arg = Some(args.next().ok_or("--track needs a track id or file")?),
            "--max-offset" => max_offset = value("--max-offset")?,
            "--car" => car_file = args.next().ok_or("--car needs a file")?,
            "--variant" => variants.push(args.next().ok_or("--variant needs a name")?),
            "--speed" => rig.speed = value("--speed")? / 3.6,
            "--release" => rig.release = value("--release")?.to_radians(),
            "--rim-inertia" => rig.rim_inertia = value("--rim-inertia")?,
            "--gain" => rig.gain = value("--gain")?,
            "--physics-delay" => rig.physics_delay_ms = value("--physics-delay")? as usize,
            "--physics-hz" => rig.physics_hz = value("--physics-hz")?,
            "--ffb-delay" => rig.ffb_delay_ms = value("--ffb-delay")? as usize,
            "--damping" => damping = Some(value("--damping")?),
            "--friction" => friction = Some(value("--friction")?),
            "--ambient" => ambient_c = value("--ambient")?,
            "--geometry" => geometry = args.next().ok_or("--geometry needs old or new")?,
            _ => {
                session = a;
                session_given = true;
            }
        }
    }
    let mut def = CarDefinition::load(Path::new("data"), &car_file)?;
    if linear {
        def = track::linear_suspension(&def);
    }
    let column = &mut def.params.steering.column;
    column.damping = damping.unwrap_or(column.damping);
    column.friction = friction.unwrap_or(column.friction);
    let rig_gain = rig.gain;
    let rig = HandsOff { gain: rig_gain * def.params.steering.ffb_scale(), ..rig };
    if hands_off_mode || signal_mode || end_stop_mode || parking_mode {
        println!("ffb: rig gain {rig_gain} x {} = {}", def.params.steering.ffb_scale_text(), rig.gain);
    }
    if hands_off_mode {
        run_hands_off(&variant(&def, &geometry, ambient_c)?.0, rig);
        if let Some(p) = &summary {
            write_summary(p, "hands-off", &car_file)?;
        }
        return Ok(());
    }
    if end_stop_mode {
        let scale = RimScale { gain: rig.gain, base_max_torque: signal_rig.base_max_torque, half_rotation: (0.5 * signal_rig.rotation_deg).to_radians() };
        let mut vrig = virtual_wheel::Rig::for_car(&def, scale, signal_rig.max_output, rig.speed);
        if let Some(lock) = &mut vrig.policy.soft_lock {
            if let Some(ramp) = lock_ramp_deg {
                let damping_s = lock.damping / lock.stiffness;
                lock.stiffness = scale.half_rotation / ramp.to_radians();
                lock.damping = damping_s * lock.stiffness;
            }
            if let Some(tau) = lock_damping_s {
                lock.damping = tau * lock.stiffness;
            }
        }
        let base = end_stop::Loop {
            rim_inertia: rig.rim_inertia,
            base_max_torque: signal_rig.base_max_torque,
            output_delay_ms,
            position_delay_ms,
            physics_delay_ms: rig.physics_delay_ms,
            speed: rig.speed,
        };
        let chattering = end_stop::run(&def, &vrig, base);
        if let Some(p) = &summary {
            write_summary(p, "end-stop", &car_file)?;
        }
        if chattering > 0 {
            return Err(format!("end-stop: {chattering} holds chatter at {output_delay_ms} ms output delay or less").into());
        }
        println!("
end-stop: every hand holds the rim still at {output_delay_ms} ms output delay or less");
        return Ok(());
    }
    if signal_mode {
        let scale = RimScale { gain: rig.gain, base_max_torque: signal_rig.base_max_torque, half_rotation: (0.5 * signal_rig.rotation_deg).to_radians() };
        let vrig = virtual_wheel::Rig::for_car(&def, scale, signal_rig.max_output, rig.speed);
        let inputs = if session_given { Some(load_inputs(Path::new(&session))?) } else { None };
        let drive = inputs.as_ref().map_or(virtual_wheel::Drive::Script, virtual_wheel::Drive::Session);
        let v = suite::run(&def, &vrig, drive, &faults, &limits, Path::new("out/ffb-replay/signal"))?;
        if let Some(p) = &summary {
            write_summary(p, "signal", &car_file)?;
        }
        if !v.passed() {
            return Err(format!("signal: {} injected faults missed, {} findings not injected", v.missed.len(), v.unexplained.len()).into());
        }
        let verdict = if faults.is_empty() { "clean, reproducible, nothing unsafe" } else { "every injected fault found at its time, nothing else" };
        println!("\nsignal: {verdict}");
        return Ok(());
    }
    if parking_mode {
        let def = variant(&def, &geometry, ambient_c)?.0;
        run_parking(&def, parking_rate, parking_brake);
        if parking_cycles > 0 {
            run_lock_to_lock(&def, parking_rate, parking_brake, parking_cycles);
        }
        if let Some(p) = &summary {
            write_summary(p, "parking", &car_file)?;
        }
        return Ok(());
    }
    if summary.is_some() {
        return Err("--summary is for the hands-off, parking, signal and end-stop rigs".into());
    }
    if track_mode {
        let sel = apex_track::TrackLibrary::select(Path::new("data"), track_arg.as_deref())?;
        return track::run(Path::new(&session), &def, &sel.file, max_offset, track_compare, wetness);
    }
    if variants.is_empty() {
        variants = vec!["old".into(), "new".into()];
    }
    let compare_two = variants.len() == 2;
    let inputs = load_inputs(Path::new(&session))?;
    println!("replaying {session}: {:.0} s of inputs", inputs.time.last().copied().unwrap_or(0.0));
    if let Some(l) = &inputs.logged {
        let (rack, assist, driver, peak) = l.summary();
        let share = if rack > 0.0 { 100.0 * assist / rack } else { 0.0 };
        println!("logged at the steering wheel: mean |rack| {rack:.2} N m, |assist| {assist:.2} ({share:.0}% of the rack), |driver| {driver:.2}; peak |rack| {peak:.2}");
    }
    println!();
    let mut results = Vec::new();
    for v in &variants {
        let (d, losses) = variant(&def, v, ambient_c)?;
        results.push(replay(&inputs, &d, losses, v, Path::new("out/ffb-replay"))?);
        println!();
    }
    if compare_two {
        compare(&results[0], &results[1], &variants[0], &variants[1]);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn def() -> CarDefinition {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        CarDefinition::load(&data, DEFAULT_CAR).expect("car data")
    }

    #[test]
    fn old_and_new_session_logs_replay_with_aero() {
        let dir = std::env::temp_dir().join(format!("apex-ffb-replay-aero-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let old = "time [s],speed [km/h],steering_wheel [deg],throttle [-],brake [-],brake_disc_fl [degC]
";
        let aero: Vec<String> = AeroOutput::telemetry_channels().iter().map(|c| format!("{} [{}]", c.name, c.unit)).collect();
        let new = format!("{},{}
", old.trim_end(), aero.join(","));
        let row = |t: f64, extra: usize| format!("{t},0,5,0,0,300{}
", ",1".repeat(extra));
        let mut loaded = Vec::new();
        for (name, header, extra) in [("old.csv", old.to_string(), 0), ("new.csv", new, aero.len())] {
            let body: String = (0..=50).map(|i| row(i as f64 * 0.01, extra)).collect();
            fs::write(dir.join(name), header + &body).unwrap();
            loaded.push(load_inputs(&dir.join(name)).unwrap());
        }
        assert_eq!(loaded[0], loaded[1]);
        assert_eq!((loaded[0].steering_deg[3], loaded[0].throttle[3], loaded[0].brake[3]), (5.0, 0.0, 0.0));

        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let car = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap();
        replay(&loaded[1], &car, Losses::new(&car), "aero", &dir).unwrap();
        let text = fs::read_to_string(dir.join("aero.csv")).unwrap();
        let header: Vec<&str> = text.lines().next().unwrap().split(',').collect();
        let last: Vec<f64> = text.lines().last().unwrap().split(',').map(|v| v.parse().unwrap()).collect();
        let col = |name: &str| last[header.iter().position(|h| h.starts_with(&format!("{name} ["))).unwrap()];
        assert!(col("ride_height_front").is_finite() && col("ride_height_rear").is_finite());
        assert_eq!((col("cla_front"), col("downforce_rear")), (0.0, 0.0));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn session_layouts_load_by_column_name() {
        let dir = std::env::temp_dir().join(format!("apex-ffb-replay-layout-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let old = "time [s],speed [km/h],steering_wheel [deg],throttle [-],brake [-]
".to_string();
        let new = "brake_disc_fl [degC],time [s],speed [km/h],steering_wheel_rate [deg/s],steering_wheel [deg],throttle [-],brake [-],fuel [kg],plank_wear [mm]
".to_string();
        let rows = |f: &dyn Fn(f64) -> String| -> String { (0..=20).map(|i| f(f64::from(i) * 0.01)).collect() };
        let old_body = rows(&|t| format!("{t},50,{},0.5,{}
", 100.0 * t, t));
        let new_body = rows(&|t| format!("400,{t},50,9,{},0.5,{},30,0.1
", 100.0 * t, t)) + "400,0.21,50,9,21";
        let mut loaded = Vec::new();
        for (name, text) in [("old.csv", old + &old_body), ("new.csv", new + &new_body)] {
            fs::write(dir.join(name), text).unwrap();
            loaded.push(load_inputs(&dir.join(name)).unwrap());
        }
        assert_eq!(loaded[0], loaded[1]);
        assert_eq!(loaded[0].time.len(), 21);
        assert_eq!((loaded[0].steering_deg[3], loaded[0].throttle[3], loaded[0].brake[3]), (3.0, 0.5, 0.03));
        fs::write(dir.join("empty.csv"), "time [s],steering_wheel [deg],throttle [-]
0,1,0
").unwrap();
        assert!(load_inputs(&dir.join("empty.csv")).unwrap_err().to_string().contains("no column brake"));
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn logged_rack_and_assist_torques_load() {
        let dir = std::env::temp_dir().join(format!("apex-ffb-replay-rack-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let head = "time [s],speed [km/h],steering_wheel [deg],throttle [-],brake [-],steering_torque [N m]";
        let body = |extra: &dyn Fn(f64) -> String| -> String { (0..=10).map(f64::from).map(|i| format!("{},50,{i},0,0,{}{}
", i * 0.01, -i, extra(i))).collect() };
        fs::write(dir.join("old.csv"), format!("{head}
{}", body(&|_| String::new()))).unwrap();
        fs::write(dir.join("new.csv"), format!("{head},rack_torque [N m],assist_torque [N m]
{}", body(&|i| format!(",{},{}", -3.0 * i, -2.0 * i)))).unwrap();
        let (old, new) = (load_inputs(&dir.join("old.csv")).unwrap(), load_inputs(&dir.join("new.csv")).unwrap());
        assert_eq!(old.logged, None);
        assert_eq!((&old.time, &old.steering_deg), (&new.time, &new.steering_deg));
        let l = new.logged.unwrap();
        assert_eq!((l.rack[4], l.assist[4], l.driver[4]), (-12.0, -8.0, -4.0));
        let (rack, assist, driver, peak) = l.summary();
        assert!((rack - 15.0).abs() < 1e-9 && (assist - 10.0).abs() < 1e-9 && (driver - 5.0).abs() < 1e-9 && peak == 30.0);
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn every_variant_replays_at_full_lock() {
        let dir = std::env::temp_dir().join(format!("apex-ffb-replay-lock-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let d = def();
        let lock = d.rack().expect("the FF1600 steers through its rack").lock.to_degrees();
        let n = 200;
        let inputs = Inputs {
            time: (0..n).map(|i| f64::from(i) * 0.01).collect(),
            steering_deg: (0..n).map(|i| -lock * f64::from(i.min(100)) / 100.0).collect(),
            throttle: vec![0.2; n as usize],
            brake: vec![0.0; n as usize],
            logged: None,
        };
        for v in ["old", "new", "no-bore", "cold", "no-thermal"] {
            let (vd, losses) = variant(&d, v, 20.0).unwrap();
            assert_eq!(vd.rack().is_some(), v != "old", "{v}");
            replay(&inputs, &vd, losses, v, &dir).unwrap();
        }
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn sources_add_up_to_the_rack() {
        let mut car = Car::new(def());
        car.set_speed(20.0);
        let mut out = CarOutput::default();
        for _ in 0..2000 {
            out = car.step(&Controls { steering_wheel_angle: 0.6, throttle: 0.3, ..Default::default() }, DT);
        }
        let s = sources(&car, &out);
        let sum = s.aligning + s.lateral + s.long + s.vertical + s.bore;
        assert!((sum - out.steering_torque).abs() < 1e-9, "{sum} vs {}", out.steering_torque);
    }

    #[test]
    fn parking_lifts_the_front_and_centres() {
        let d = def();
        let (out_ramp, back, _) = parking_sweep(&d, 90f64.to_radians(), 0.0);
        let at = |v: &Sweep, deg: f64| v.iter().min_by(|a, b| (a.0 - deg.to_radians()).abs().total_cmp(&(b.0 - deg.to_radians()).abs())).unwrap().1;
        let (o, b) = (at(&out_ramp, 150.0), at(&back, 150.0));
        assert!(o.front_rise > 0.15 && o.roll > 0.03, "{o:?}");
        assert!(o.rack < -8.0 && b.rack > 5.0 && o.rack + b.rack < 0.0, "out {} back {}", o.rack, b.rack);
    }

    #[test]
    fn crisp_friction_needs_the_ffb_thread() {
        let d = def();
        let rig = HandsOff {
            speed: 0.0,
            release: 0.0,
            rim_inertia: 0.04,
            gain: 0.5,
            physics_delay_ms: PHYSICS_DELAY_MS,
            ffb_delay_ms: FFB_DELAY_MS,
            physics_hz: 1000.0,
        };
        let new = Losses::new(&d);
        let l = Losses { column: ColumnParams { friction: 0.5, friction_speed: 0.05, ..new.column }, ..new };
        let physics = spin_down(rig, Placement::Physics(Losses { velocity_tau: OLD_VELOCITY_TAU, ..l }));
        let ffb = spin_down(rig, Placement::Ffb(l));
        assert!(ffb <= 1 && physics >= 10, "reversals: FFB {ffb}, physics {physics}");
        assert!(spin_down(rig, Placement::Ffb(new)) <= 1);
    }

    #[test]
    fn released_wheel_returns_to_centre() {
        let d = def();
        let rig = HandsOff {
            speed: 100.0 / 3.6,
            release: 10f64.to_radians(),
            rim_inertia: 0.04,
            gain: 0.5,
            physics_delay_ms: PHYSICS_DELAY_MS,
            ffb_delay_ms: FFB_DELAY_MS,
            physics_hz: 1000.0,
        };
        let new = hands_off(&d, rig, Placement::Ffb(Losses::new(&d)));
        let old = hands_off(&d, rig, Placement::Physics(Losses::old()));
        assert!(new.settle.is_some(), "{new:?}");
        assert!(new.residual < 0.5, "{new:?}");
        assert!(new.overshoot <= old.overshoot + 0.5, "new {new:?} old {old:?}");
    }
}
