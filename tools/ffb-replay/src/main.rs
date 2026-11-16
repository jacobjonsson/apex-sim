//! Offline force-feedback analysis. No devices are touched: safe to run at
//! any time.
//!
//! **Replay** (default): replays the driver inputs recorded by `drive`
//! (out/drive/session.csv) through the physics, open loop, and breaks the
//! torque at the steering wheel into its physical sources:
//!
//!   aligning   tire Mz from pneumatic trail (the "feel" of grip)
//!   lateral    Fy about the steering axis (mechanical trail)
//!   long       Fx about the steering axis (scrub radius; on a driven front with
//!              its half-shaft torque, about the wheel-centre offset)
//!   vertical   Fz about the steering axis (KPI and caster jacking)
//!   bore       contact-patch twist (parking-speed effort)
//!   column     column friction and damping, from the recorded wheel speed
//!
//! Open loop means the car will not retrace the original path exactly (no
//! driver correcting it), so compare statistics, not individual samples.
//!
//! **Hands-off** (`hands-off`): the car at speed with the wheel held turned,
//! then let go. A simulated rim (its inertia only, no hands) is driven by
//! the rack torque through physics' delay and by the column losses through
//! either the FFB thread's delay or physics'. Prints how the wheel returns to
//! centre: the numbers behind putting column friction and damping on the
//! FFB thread.
//!
//! **Track** (`track`): the session's recorded line and speed driven on the
//! track by a path follower, with point-contact and enveloping tires;
//! prints the rack-torque rumble on kerbs and elsewhere (see `track.rs`).
//! The default replay runs on flat ground, where both tire models agree.
//!
//! Usage: ffb-replay [SESSION_CSV] [--car FILE] [--variant NAME]...
//!        ffb-replay hands-off [--car FILE] [--speed KMH] [--release DEG]
//!                             [--rim-inertia KG_M2] [--gain G]
//!                             [--physics-delay MS] [--ffb-delay MS]
//!                             [--geometry old|new]
//!        ffb-replay track [SESSION_CSV] [--car FILE] [--track TRACK]
//!                         [--max-offset M] [--suspension | --lines]
//!                         [--wet W]
//! TRACK: a track library id (`brands_hatch_indy`, see
//! data/tracks/library.toml) or a track file relative to data/; default
//! the library's first track (apex_park).
//! --damping and --friction override the car's column (all modes); --linear
//! drops the car's linkage (or hardpoints), bump stops and droop limits
//! (kinematics linearised about ride height). track --suspension compares that linear
//! suspension with the car file's instead of point contact with enveloping.
//! Variants: old (before APE-9: vertical steering axis through the trail,
//! the drive tool's ffb_damping stand-in), new (kingpin geometry and column
//! model), no-bore, cold (new with the tires starting at --ambient C,
//! default 20 degC; the others start warm, as `Car::new`), no-thermal (new
//! with tire temperature not changing the grip). Default: old and new,
//! compared; two variants named on the command line are compared too.

mod track;

use apex_core::telemetry::{Channel, Recorder};
use apex_tire::thermal::ZERO_CELSIUS;
use apex_tire::{Ambient, Tire};
use apex_vehicle::car::{FL, FR};
use apex_vehicle::steering::ColumnParams;
use apex_vehicle::{Car, CarDefinition, CarOutput, Controls};
use std::error::Error;
use std::fs::{self, File};
use std::io::BufWriter;
use std::path::Path;
use std::process::ExitCode;
use std::sync::Arc;

type AnyResult<T> = Result<T, Box<dyn Error>>;

const DEFAULT_SESSION: &str = "out/drive/session.csv";
const DEFAULT_CAR: &str = "cars/ff1600_placeholder.toml";
const DT: f64 = 1e-3;
const SPEED_BANDS: [(f64, f64); 5] = [(0.0, 2.0), (2.0, 10.0), (10.0, 30.0), (30.0, 60.0), (60.0, 400.0)];

/// The drive tool's old column stand-in: `ffb_damping` 0.015 device
/// fraction per rad/s on a 12 N m base at gain 0.5, i.e. 0.36 N m s/rad at
/// the car's wheel, on a 10 ms low-passed wheel speed in the physics loop.
const OLD_DAMPING: f64 = 0.015 * 12.0 / 0.5;
const OLD_VELOCITY_TAU: f64 = 0.010;
/// Wheel-speed filter on the FFB thread (apex_platform::ffb).
const FFB_VELOCITY_TAU: f64 = 0.003;

struct Inputs {
    time: Vec<f64>,
    steering_deg: Vec<f64>,
    throttle: Vec<f64>,
    brake: Vec<f64>,
}

fn load_inputs(path: &Path) -> AnyResult<Inputs> {
    let text = fs::read_to_string(path).map_err(|e| format!("reading {}: {e}", path.display()))?;
    let mut lines = text.lines();
    let header: Vec<&str> = lines.next().ok_or("empty session file")?.split(',').collect();
    let col = |name: &str| header.iter().position(|h| h.starts_with(name)).ok_or(format!("no column {name}"));
    let (t, s, th, b) = (col("time")?, col("steering_wheel")?, col("throttle")?, col("brake")?);
    let mut inp = Inputs { time: vec![], steering_deg: vec![], throttle: vec![], brake: vec![] };
    for line in lines {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap_or(0.0)).collect();
        inp.time.push(v[t]);
        inp.steering_deg.push(v[s]);
        inp.throttle.push(v[th]);
        inp.brake.push(v[b]);
    }
    Ok(inp)
}

/// Linear interpolation of a recorded channel at time `t`.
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

/// Column friction and damping as rendered: a model, the wheel-speed filter
/// in front of it, and where it runs.
#[derive(Debug, Clone, Copy)]
struct Losses {
    column: ColumnParams,
    velocity_tau: f64,
    /// Tires at the start: None = warm (`Car::new`), Some(degC) = at that
    /// ambient; `thermal_grip` false = temperatures do not change the grip.
    cold_tires: Option<f64>,
    thermal_grip: bool,
}

impl Losses {
    fn old() -> Self {
        let column = ColumnParams { inertia: 0.0, friction: 0.0, damping: OLD_DAMPING, friction_speed: 1.0 };
        Self { column, velocity_tau: OLD_VELOCITY_TAU, cold_tires: None, thermal_grip: true }
    }

    fn new(def: &CarDefinition) -> Self {
        Self { column: def.params.steering.column, velocity_tau: FFB_VELOCITY_TAU, cold_tires: None, thermal_grip: true }
    }
}

/// Car and column losses for a variant.
fn variant(def: &CarDefinition, name: &str, ambient_c: f64) -> AnyResult<(CarDefinition, Losses)> {
    let mut def = def.clone();
    let losses = match name {
        "new" => Losses::new(&def),
        "old" => {
            let s = &mut def.params.steering;
            (s.caster_deg, s.kpi_deg, s.scrub_radius) = (0.0, 0.0, 0.0);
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

/// Torque at the steering wheel by source [N m].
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
        let steered = axis.steer(axis.solve(c.steer_angle).0);
        let m = |fx, fy, fz, mz| axis.moment(&steered, fx, fy, fz, mz) * c.kingpin_gear;
        s.aligning += m(0.0, 0.0, 0.0, w.forces.mz - w.bore_torque);
        s.bore += m(0.0, 0.0, 0.0, w.bore_torque);
        s.lateral += m(0.0, w.forces.fy, 0.0, 0.0);
        // A driven front: plus its half-shaft's torque about the kingpin
        // (with the drive force, about the wheel-centre offset).
        let shaft = out.drivetrain.wheel_torques[i] * axis.drive_lever(&steered) * c.kingpin_gear;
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

/// Per-sample results of one replay, for comparing variants.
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
    }
    let mut bands = [Band::default(); SPEED_BANDS.len()];
    let mut rec = Recorder::new(vec![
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
    ]);
    let end = *inputs.time.last().ok_or("no samples")?;
    let (mut h1, mut h2, mut h3) = (0, 0, 0);
    let mut t = inputs.time[0];
    let mut step = 0u64;
    let mut prev_sw: Option<f64> = None;
    let mut omega = 0.0;
    let mut felt_series = Vec::new();
    while t < end {
        let c = Controls {
            steering_wheel_angle: sample(&inputs.time, &inputs.steering_deg, t, &mut h1).to_radians(),
            throttle: sample(&inputs.time, &inputs.throttle, t, &mut h2),
            brake: sample(&inputs.time, &inputs.brake, t, &mut h3),
            clutch: None,
        };
        let raw = prev_sw.map_or(0.0, |p| (c.steering_wheel_angle - p) / DT);
        prev_sw = Some(c.steering_wheel_angle);
        omega += (raw - omega) * (1.0 - (-DT / losses.velocity_tau).exp());
        let column = losses.column.torque(omega);

        let out = car.step(&c, DT);
        let s = sources(&car, &out);
        let felt = out.steering_torque + column;
        felt_series.push(felt);
        let speed = car.body_velocity().x * 3.6;
        if let Some(b) = SPEED_BANDS.iter().position(|(lo, hi)| speed.abs() >= *lo && speed.abs() < *hi) {
            let band = &mut bands[b];
            band.n += 1;
            band.felt += felt.abs();
            band.rack += out.steering_torque.abs();
            for (acc, v) in band.s.iter_mut().zip([s.aligning, s.lateral, s.long, s.vertical, s.bore, column]) {
                *acc += v.abs();
            }
            band.peak = band.peak.max(felt.abs());
        }
        if step.is_multiple_of(10) {
            rec.record(&[
                t,
                speed,
                c.steering_wheel_angle.to_degrees(),
                felt,
                out.steering_torque,
                s.aligning,
                s.lateral,
                s.long,
                s.vertical,
                s.bore,
                column,
            ]);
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

// ------------------------------------------------------------------ hands-off

#[derive(Debug, Clone, Copy)]
struct HandsOff {
    speed: f64,
    release: f64,
    rim_inertia: f64,
    gain: f64,
    /// Delays from the wheel's position to the torque it gets [ms]: physics
    /// (read, step, hand over, write, device) and the FFB thread.
    physics_delay_ms: usize,
    ffb_delay_ms: usize,
}

/// Default delays [ms]: physics ~12 ms with device filtering (as estimated
/// for the old soft lock, which chattered at ~10 Hz), the FFB thread about
/// one tick.
const PHYSICS_DELAY_MS: usize = 12;
const FFB_DELAY_MS: usize = 2;

/// Where the column losses are computed.
#[derive(Debug, Clone, Copy)]
enum Placement {
    None,
    Physics(Losses),
    Ffb(Losses),
}

#[derive(Debug, Clone, Copy)]
struct Release {
    /// Times the wheel swings through centre (beyond 0.5 deg either side).
    crossings: usize,
    /// Largest swing past centre [deg].
    overshoot: f64,
    /// Time after release until the wheel stays within 1 deg of centre [s].
    settle: Option<f64>,
    /// Peak-to-peak wheel angle over the last second [deg].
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
    for k in 0..steps {
        let err = rig.speed - car.body_velocity().x;
        let c = Controls { steering_wheel_angle: angle, throttle: (0.5 * err).clamp(0.0, 1.0), brake: 0.0, clutch: None };
        let out = car.step(&c, DT);
        rack.push(out.steering_torque);
        let losses = match placement {
            Placement::None => None,
            Placement::Physics(l) | Placement::Ffb(l) => Some(l),
        };
        if let Some(l) = losses {
            omega += ((angle - prev) / DT - omega) * (1.0 - (-DT / l.velocity_tau).exp());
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
    // Swings through centre: sign changes between excursions beyond 0.5 deg
    // (ignores dithering about centre once settled).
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

/// The rim alone (no car, no hands) flicked at 3 rad/s: only the column
/// losses act on it. Returns how many times it reverses before it stops.
/// The losses' slope at rest (friction / friction_speed + damping) is a
/// delayed damper on the rim's inertia, stable only while slope x delay /
/// inertia < pi/2, so more delay leaves less room for crisp friction.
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
        omega += ((angle - prev) / DT - omega) * (1.0 - (-DT / losses.velocity_tau).exp());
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
        "hands-off release from {:.0} deg at {:.0} km/h: rim {:.3} kg m^2, gain {}, physics delay {} ms, FFB thread {} ms",
        rig.release.to_degrees(),
        rig.speed * 3.6,
        rig.rim_inertia,
        rig.gain,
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
    for (name, p) in rows {
        let r = hands_off(def, rig, p);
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
        println!("  {fs:<44} {physics:>9} {:>9}", spin_down(rig, Placement::Ffb(l)));
    }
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
    };
    let mut geometry = "new".to_string();
    let (mut damping, mut friction) = (None, None);
    let mut hands_off_mode = false;
    let mut track_mode = false;
    let mut linear = false;
    let mut track_compare = track::Compare::Contact;
    let mut wetness = None;
    let mut track_arg = None;
    let mut max_offset = 7.0;
    let mut ambient_c = 20.0;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut value = |what: &str| -> AnyResult<f64> {
            Ok(args.next().ok_or(format!("{what} needs a value"))?.parse::<f64>()?)
        };
        match a.as_str() {
            "hands-off" => hands_off_mode = true,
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
            "--ffb-delay" => rig.ffb_delay_ms = value("--ffb-delay")? as usize,
            "--damping" => damping = Some(value("--damping")?),
            "--friction" => friction = Some(value("--friction")?),
            "--ambient" => ambient_c = value("--ambient")?,
            "--geometry" => geometry = args.next().ok_or("--geometry needs old or new")?,
            _ => session = a,
        }
    }
    let mut def = CarDefinition::load(Path::new("data"), &car_file)?;
    if linear {
        def = track::linear_suspension(&def);
    }
    let column = &mut def.params.steering.column;
    column.damping = damping.unwrap_or(column.damping);
    column.friction = friction.unwrap_or(column.friction);
    if hands_off_mode {
        run_hands_off(&variant(&def, &geometry, ambient_c)?.0, rig);
        return Ok(());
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
    println!("replaying {session}: {:.0} s of inputs\n", inputs.time.last().copied().unwrap_or(0.0));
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

    /// The sources add up to the rack torque the car reports.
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

    /// Crisp friction (narrow tanh band) on a free rim: a limit cycle when
    /// computed in physics, a clean stop on the FFB thread.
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
        };
        let new = Losses::new(&d);
        // Fixed friction so the demonstration does not depend on the tuned default.
        let l = Losses { column: ColumnParams { friction: 0.5, friction_speed: 0.05, ..new.column }, ..new };
        let physics = spin_down(rig, Placement::Physics(Losses { velocity_tau: OLD_VELOCITY_TAU, ..l }));
        let ffb = spin_down(rig, Placement::Ffb(l));
        assert!(ffb <= 1 && physics >= 10, "reversals: FFB {ffb}, physics {physics}");
        // The shipped band is stable either way.
        assert!(spin_down(rig, Placement::Ffb(new)) <= 1);
    }

    /// Let go of the wheel at 100 km/h: with the column on the FFB thread it
    /// comes back to centre at least as cleanly as with the old stand-in.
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
        };
        let new = hands_off(&d, rig, Placement::Ffb(Losses::new(&d)));
        let old = hands_off(&d, rig, Placement::Physics(Losses::old()));
        assert!(new.settle.is_some(), "{new:?}");
        assert!(new.residual < 0.5, "{new:?}");
        assert!(new.overshoot <= old.overshoot + 0.5, "new {new:?} old {old:?}");
    }
}
