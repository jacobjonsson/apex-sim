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
//!              its half-shaft torque, about the wheel-centre offset, and
//!              through CV joints their couple: torque steer)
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
//! **Parking** (`parking`): the car at rest (free to roll, or held on the
//! brake pedal with `--brake`), the wheel turned slowly to full lock both
//! ways and back; prints the rack torque against the
//! steering-wheel angle turning out and coming back (centring and
//! hysteresis), its sources, how far the body rises over the front axle,
//! and where the contact patch goes. With `--cycles N`, then saws the
//! wheel lock to lock N times and prints how far the car moves each cycle
//! and how long each brake slipped.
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
//!                             [--physics-hz HZ]
//!                             [--geometry old|new]
//!        ffb-replay parking [--car FILE] [--rate DEG_PER_S] [--brake PEDAL]
//!                           [--cycles N] [--geometry old|new]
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
//! the drive tool's ffb_damping stand-in, steered by `ratio` and
//! `ackermann` rather than through the rack), new (kingpin geometry and column
//! model), no-bore, cold (new with the tires and brakes starting at
//! --ambient C, default 20 degC; the others start warm, as `Car::new`), no-thermal (new
//! with tire temperature not changing the grip). Default: old and new,
//! compared; two variants named on the command line are compared too.

mod track;

use apex_core::telemetry::{Channel, Recorder};
use apex_tire::thermal::ZERO_CELSIUS;
use apex_tire::{Ambient, Tire};
use apex_vehicle::car::{FL, FR};
use apex_vehicle::steering::ColumnParams;
use apex_core::math::Vec3;
use apex_vehicle::{AeroOutput, Car, CarDefinition, CarOutput, Controls};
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

#[derive(Debug, PartialEq)]
struct Inputs {
    time: Vec<f64>,
    steering_deg: Vec<f64>,
    throttle: Vec<f64>,
    brake: Vec<f64>,
    /// The torques `drive` logged (APE-275), when the log has them.
    logged: Option<Logged>,
}

/// The steering torques of a session log at the rim [N m] (APE-275): the
/// rack's (tires and contacts), the power steering's share and the
/// driver's (what the force feedback played).
#[derive(Debug, PartialEq, Default)]
struct Logged {
    rack: Vec<f64>,
    assist: Vec<f64>,
    driver: Vec<f64>,
}

impl Logged {
    /// Mean |rack|, |assist|, |driver| and the peak |rack| [N m].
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
    // By name (the unit after it dropped), so channels added anywhere in
    // the log (aero, brakes, driveline, ...) and older logs without them
    // both load, and "brake" is not "brake_disc_fl".
    let col = |name: &str| {
        header.iter().position(|h| h.split(" [").next().is_some_and(|n| n.trim() == name)).ok_or(format!("no column {name}"))
    };
    let (t, s, th, b) = (col("time")?, col("steering_wheel")?, col("throttle")?, col("brake")?);
    // The rack's and the assist's torque (APE-275): logs from before them
    // still load, without.
    let torques = col("rack_torque").ok().zip(col("assist_torque").ok()).zip(col("steering_torque").ok());
    let need = t.max(s).max(th).max(b).max(torques.map_or(0, |((r, a), d)| r.max(a).max(d)));
    let mut inp = Inputs { time: vec![], steering_deg: vec![], throttle: vec![], brake: vec![], logged: torques.map(|_| Logged::default()) };
    for line in lines {
        let v: Vec<f64> = line.split(',').map(|x| x.trim().parse().unwrap_or(0.0)).collect();
        if v.len() <= need {
            continue; // a row cut short (the log stopped mid-write)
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
    /// Tires and brakes at the start: None = warm (`Car::new`), Some(degC)
    /// = at that ambient; `thermal_grip` false = temperatures do not change the grip.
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

/// Car and column losses for a variant.
fn variant(def: &CarDefinition, name: &str, ambient_c: f64) -> AnyResult<(CarDefinition, Losses)> {
    let mut def = def.clone();
    let losses = match name {
        "new" => Losses::new(&def),
        "old" => {
            let s = &mut def.params.steering;
            (s.caster_deg, s.kpi_deg, s.scrub_radius) = (0.0, 0.0, 0.0);
            // Steered by `ratio` and `ackermann`, as before the rack
            // (APE-223): a `[front.linkage]` builds its hardpoints from the
            // axis above, and with the axis vertical the tie rod no longer
            // follows the rack to the lock (APE-257). The steering's
            // stiffness acts along the rack, so it goes with it.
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
        // As the car takes them: the ground normal in the body frame, the
        // wheel on its lowest point towards the surface (APE-227).
        let n = c.normal;
        let steered = axis.steer(axis.solve(c.steer_angle).0).on_ground(c.surface_normal);
        let ((ss, cs), (sc, cc)) = (c.steer_angle.sin_cos(), steered.camber.sin_cos());
        let hx = Vec3::new(-ss * cc, cs * cc, -sc).cross(n).try_normalize().unwrap_or(Vec3::X);
        let hy = n.cross(hx);
        let m = |fx: f64, fy: f64, fz: f64, mz: f64| axis.moment_of(&steered, hx * fx + hy * fy + n * fz, n, mz) * c.kingpin_gear;
        s.aligning += m(0.0, 0.0, 0.0, w.forces.mz - w.bore_torque);
        s.bore += m(0.0, 0.0, 0.0, w.bore_torque);
        s.lateral += m(0.0, w.forces.fy, 0.0, 0.0);
        // A driven front: plus its half-shaft's torque about the kingpin
        // (with the drive force, about the wheel-centre offset; through CV
        // joints with their couple, the torque steer, APE-218).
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
        // The brakes start cold with the tires, as `drive` starts them
        // (APE-222).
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
    // The aero the replayed car ran with (APE-212): ride heights, balance,
    // downforce per axle, as in the drive log.
    channels.extend(AeroOutput::telemetry_channels());
    // The power steering's share and the driver's (APE-275); "rack" is
    // the rack's whole torque, the driver's without power steering.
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
    // Lowest ride height front / rear [m] and most downforce front / rear
    // [N] over the replay.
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
        omega += (raw - omega) * (1.0 - (-DT / losses.velocity_tau).exp());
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
    /// The physics' rate [Hz]: it steps at this rate and its torque is
    /// held between steps (the FFB thread runs at 1 kHz).
    physics_hz: f64,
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
    // The physics steps when its clock falls behind the FFB thread's 1 kHz
    // ticks; its torque is held in between.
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

// ------------------------------------------------------------------ parking

/// One sample of the parking sweep.
#[derive(Debug, Clone, Copy, Default)]
struct ParkingSample {
    /// Torque at the steering wheel [N m] (what the hands hold: the rack's
    /// less any power assist) and the rack's sources.
    rack: f64,
    s: Sources,
    /// The power steering's assist at the steering wheel [N m] (APE-265).
    assist: f64,
    /// Rise of the body over the front axle's middle [mm] and its roll
    /// [deg, positive = left side up].
    front_rise: f64,
    roll: f64,
}

/// A sweep's samples against steering-wheel angle [rad].
type Sweep = Vec<(f64, ParkingSample)>;

/// The parking sweep: the car at rest, the wheel turned at `rate` [rad/s]
/// from centre to left lock, across to right lock and back to centre, a
/// pause at each end. Returns (steering-wheel angle, sample) for the first
/// ramp (out) and for the left half of the second (back), and the car.
fn parking_sweep(def: &CarDefinition, rate: f64, brake: f64) -> (Sweep, Sweep, Car) {
    let mut car = Car::new(def.clone());
    let s = &def.params.steering;
    let lock = s.lock();
    let ramp = lock / rate;
    let (settle, pause) = (1.0, 0.5);
    // Sweep angle at time t.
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
    let mut start = None; // ride height as the sweep starts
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
            roll: side.z.asin().to_degrees(),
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

/// Prints the standstill steering effort: rack torque against
/// steering-wheel angle turning out to lock and coming back, its sources,
/// and how far the body rises; `brake` is the pedal held throughout.
fn run_parking(def: &CarDefinition, rate_deg_s: f64, brake: f64) {
    let rate = rate_deg_s.to_radians();
    let (out_ramp, back, car) = parking_sweep(def, rate, brake);
    let column = def.params.steering.felt_column().torque(rate);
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
    // The front-left wheel's contact point as the kingpin geometry puts it,
    // relative to where it is unsteered (the car's last step: at rest).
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

/// Saws the wheel lock to lock and back `cycles` times at rest (at `rate`
/// [rad/s], 2 s at centre after each) on the brake pedal `brake` and prints
/// how far the car moves each cycle, where it ends, and per wheel how long
/// it turned (under its brake, if any) and the most torque the tire asked
/// of the brake against its capacity (APE-235: a brake that slips lets
/// the car shuffle).
fn run_lock_to_lock(def: &CarDefinition, rate_deg_s: f64, brake: f64, cycles: usize) {
    let mut car = Car::new(def.clone());
    let s = &def.params.steering;
    let lock = s.lock();
    let held = Controls { brake, ..Default::default() };
    for _ in 0..(2.0 / DT) as usize {
        car.step(&held, DT);
    }
    let start = car.position;
    let n = (lock / rate_deg_s.to_radians() / DT).round() as usize;
    println!("
lock to lock at rest, {cycles} cycles at {rate_deg_s:.0} deg/s, brake pedal {brake}");
    println!("  {:>5} {:>8} | {:>27} | {:>23}", "cycle", "moved mm", "wheel turning s (FL FR RL RR)", "tire / brake torque max");
    let mut capacity = [0.0; 4];
    for c in 1..=cycles {
        let before = car.position;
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
            (car.position - before).length() * 1e3,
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
    let d = (car.position - start) * 1e3;
    println!("  net {:.3} mm forward, {:.3} left, {:.3} up; brake capacity {:.0} / {:.0} N m front / rear", d.x, d.y, d.z, capacity[0], capacity[2]);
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
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        let mut value = |what: &str| -> AnyResult<f64> {
            Ok(args.next().ok_or(format!("{what} needs a value"))?.parse::<f64>()?)
        };
        match a.as_str() {
            "hands-off" => hands_off_mode = true,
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
    if parking_mode {
        let def = variant(&def, &geometry, ambient_c)?.0;
        run_parking(&def, parking_rate, parking_brake);
        if parking_cycles > 0 {
            run_lock_to_lock(&def, parking_rate, parking_brake, parking_cycles);
        }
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
    println!("replaying {session}: {:.0} s of inputs", inputs.time.last().copied().unwrap_or(0.0));
    // What `drive` played (APE-275): with contacts, which the replay has
    // not, so its rack can differ.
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

    /// Session logs from before the aero channels (APE-212) and after both
    /// load (columns are found by name), and a replay logs the aero.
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
        let av21 = CarDefinition::load(&data, "cars/av21.toml").unwrap();
        replay(&loaded[1], &av21, Losses::new(&av21), "aero", &dir).unwrap();
        let text = fs::read_to_string(dir.join("aero.csv")).unwrap();
        let header: Vec<&str> = text.lines().next().unwrap().split(',').collect();
        let last: Vec<f64> = text.lines().last().unwrap().split(',').map(|v| v.parse().unwrap()).collect();
        let col = |name: &str| last[header.iter().position(|h| h.starts_with(&format!("{name} ["))).unwrap()];
        // At rest on its design ride height, 30 / 50 mm (the map's).
        assert!((col("ride_height_front") - 30.0).abs() < 2.0, "{}", col("ride_height_front"));
        assert!((col("ride_height_rear") - 50.0).abs() < 2.0, "{}", col("ride_height_rear"));
        assert!(col("cla_front") > 0.0 && col("downforce_rear") >= 0.0);
        let _ = fs::remove_dir_all(&dir);
    }

    /// A log of today's layout (APE-257): channels added before and after
    /// the inputs, one whose name starts with an input's ("brake_disc_fl"
    /// ahead of "brake"), and a last row cut short as a log stopped
    /// mid-write, loads the same as the oldest layout.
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

    /// The rack's and the assist's torque (APE-275) load by name with the
    /// driver's when the log has them; without them (older logs) the
    /// inputs load as before.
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

    /// Every variant replays the wheel held at the rack's end stop (APE-257:
    /// "old" builds the hardpoints with a vertical axis, where the tie rod
    /// cannot follow the rack to the lock, and panicked in the linkage).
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

    /// Parking: the wheels' drop lifts the front as they turn (APE-72), and
    /// the rack holds more torque turning out than coming back (the patch's
    /// twist and drag), centring on the way.
    #[test]
    fn parking_lifts_the_front_and_centres() {
        let d = def();
        let (out_ramp, back, _) = parking_sweep(&d, 90f64.to_radians(), 0.0);
        let at = |v: &Sweep, deg: f64| v.iter().min_by(|a, b| (a.0 - deg.to_radians()).abs().total_cmp(&(b.0 - deg.to_radians()).abs())).unwrap().1;
        let (o, b) = (at(&out_ramp, 150.0), at(&back, 150.0));
        assert!(o.front_rise > 0.15 && o.roll > 0.03, "{o:?}");
        assert!(o.rack < -8.0 && b.rack > 5.0 && o.rack + b.rack < 0.0, "out {} back {}", o.rack, b.rack);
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
            physics_hz: 1000.0,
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
            physics_hz: 1000.0,
        };
        let new = hands_off(&d, rig, Placement::Ffb(Losses::new(&d)));
        let old = hands_off(&d, rig, Placement::Physics(Losses::old()));
        assert!(new.settle.is_some(), "{new:?}");
        assert!(new.residual < 0.5, "{new:?}");
        assert!(new.overshoot <= old.overshoot + 0.5, "new {new:?} old {old:?}");
    }

    /// The Golf's parking effort (APE-278): through the progressive rack the
    /// rack's torque at the rim keeps rising to the lock, but the boost
    /// keeps the driver's share turning out near 3 N m all the way, and
    /// the rim never above the rack nor against it.
    #[test]
    fn golf_parking_stays_light_to_the_lock() {
        let d = CarDefinition::load(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../data")), "cars/golf_gti_mk7.toml").expect("car");
        let (out_ramp, _, _) = parking_sweep(&d, 90f64.to_radians(), 0.0);
        let lock = d.params.steering.lock().to_degrees();
        for (sw, p) in &out_ramp {
            let deg = sw.to_degrees();
            let rack = p.rack + p.assist;
            assert!(p.rack * rack >= 0.0 && p.rack.abs() <= rack.abs() + 1e-9, "{deg:.0} deg: rim {} rack {rack}", p.rack);
            if deg > 75.0 {
                assert!((2.8..3.5).contains(&-p.rack), "{deg:.0} deg of {lock:.0}: driver {}", p.rack);
            }
        }
        let last = out_ramp.last().unwrap().1;
        assert!(-(last.rack + last.assist) > 55.0, "rack at the lock {}", last.rack + last.assist);
    }

    /// The Golf's power steering (APE-265): let go at 100 km/h, its wheel
    /// comes back and settles, with physics at 1 kHz and at 360 Hz. Without
    /// the assist the heavy rack torque holds it in a limit cycle.
    #[test]
    fn golf_released_wheel_settles_with_power_steering() {
        let d = CarDefinition::load(Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../data")), "cars/golf_gti_mk7.toml").expect("car");
        for physics_hz in [1000.0, 360.0] {
            let rig = HandsOff {
                speed: 100.0 / 3.6,
                release: 10f64.to_radians(),
                rim_inertia: 0.04,
                gain: 0.5,
                physics_delay_ms: PHYSICS_DELAY_MS,
                ffb_delay_ms: FFB_DELAY_MS,
                physics_hz,
            };
            let r = hands_off(&d, rig, Placement::Ffb(Losses::new(&d)));
            assert!(r.settle.is_some_and(|s| s < 2.5) && r.residual < 0.3 && r.overshoot < 10.0, "{physics_hz} Hz: {r:?}");
            if physics_hz == 1000.0 {
                let mut bare = d.clone();
                bare.params.steering.assist = None;
                let b = hands_off(&bare, rig, Placement::Ffb(Losses::new(&bare)));
                assert!(b.settle.is_none(), "{b:?}");
            }
        }
    }
}
