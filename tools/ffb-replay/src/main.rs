//! Offline force-feedback analysis: replays the driver inputs recorded by
//! `drive` (out/drive/session.csv) through the physics, open loop, and breaks
//! the steering-column torque into its physical sources:
//!
//!   aligning   tire Mz from pneumatic trail (the "feel" of grip)
//!   caster     lateral force x mechanical trail
//!   bore       contact-patch twist (parking-speed effort)
//!
//! Open loop means the car will not retrace the original path exactly (no
//! driver correcting it), so compare statistics, not individual samples.
//! No devices are touched: safe to run at any time.
//!
//! Usage: ffb-replay [SESSION_CSV] [--car FILE] [--variant NAME]...
//! Variants: baseline (default), no-bore. Several may be given.

use apex_core::telemetry::{Channel, Recorder};
use apex_tire::Tire;
use apex_vehicle::car::{FL, FR};
use apex_vehicle::{Car, CarDefinition, Controls};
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

fn variant(def: &CarDefinition, name: &str) -> AnyResult<CarDefinition> {
    let mut def = def.clone();
    match name {
        "baseline" => {}
        "no-bore" => {
            let mut t: Tire = (*def.front_tire).clone();
            t.structure.patch_radius = 1e-9;
            def.front_tire = Arc::new(t);
        }
        other => return Err(format!("unknown variant {other:?}").into()),
    }
    Ok(def)
}

#[derive(Default, Clone, Copy)]
struct Band {
    n: usize,
    total: f64,
    aligning: f64,
    caster: f64,
    bore: f64,
    peak: f64,
}

fn run(inputs: &Inputs, def: &CarDefinition, name: &str, out_dir: &Path) -> AnyResult<()> {
    let ratio = def.params.steering.ratio;
    let trail = def.params.steering.mechanical_trail;
    let mut car = Car::new(def.clone());
    let mut bands = [Band::default(); SPEED_BANDS.len()];
    let mut rec = Recorder::new(vec![
        Channel::new("time", "s"),
        Channel::new("speed", "km/h"),
        Channel::new("steering_wheel", "deg"),
        Channel::new("total", "N m"),
        Channel::new("aligning", "N m"),
        Channel::new("caster", "N m"),
        Channel::new("bore", "N m"),
    ]);
    let end = *inputs.time.last().ok_or("no samples")?;
    let (mut h1, mut h2, mut h3) = (0, 0, 0);
    let mut t = inputs.time[0];
    let mut step = 0u64;
    while t < end {
        let c = Controls {
            steering_wheel_angle: sample(&inputs.time, &inputs.steering_deg, t, &mut h1).to_radians(),
            throttle: sample(&inputs.time, &inputs.throttle, t, &mut h2),
            brake: sample(&inputs.time, &inputs.brake, t, &mut h3),
            clutch: None,
        };
        let out = car.step(&c, DT);
        // Column torque by source (sum over both fronts, through the ratio).
        let (mut aligning, mut caster, mut bore) = (0.0, 0.0, 0.0);
        for i in [FL, FR] {
            let w = &out.corners[i].wheel;
            bore += w.bore_torque / ratio;
            aligning += (w.forces.mz - w.bore_torque) / ratio;
            caster += -w.forces.fy * trail / ratio;
        }
        let speed = car.body_velocity().x * 3.6;
        if let Some(b) = SPEED_BANDS.iter().position(|(lo, hi)| speed.abs() >= *lo && speed.abs() < *hi) {
            let band = &mut bands[b];
            band.n += 1;
            band.total += out.steering_torque.abs();
            band.aligning += aligning.abs();
            band.caster += caster.abs();
            band.bore += bore.abs();
            band.peak = band.peak.max(out.steering_torque.abs());
        }
        if step.is_multiple_of(10) {
            rec.record(&[t, speed, c.steering_wheel_angle.to_degrees(), out.steering_torque, aligning, caster, bore]);
        }
        step += 1;
        t += DT;
    }

    println!("variant {name}: mean |column torque| by speed, and its sources (N m)");
    println!("  {:>11} {:>7} {:>7} {:>9} {:>7} {:>7} {:>7}", "speed", "share", "total", "aligning", "caster", "bore", "peak");
    let all: usize = bands.iter().map(|b| b.n).sum();
    for ((lo, hi), b) in SPEED_BANDS.iter().zip(&bands) {
        if b.n == 0 {
            continue;
        }
        let n = b.n as f64;
        println!(
            "  {lo:>4.0}-{hi:<3.0}km/h {:>6.0}% {:>7.2} {:>9.2} {:>7.2} {:>7.2} {:>7.2}",
            100.0 * n / all as f64,
            b.total / n,
            b.aligning / n,
            b.caster / n,
            b.bore / n,
            b.peak
        );
    }
    fs::create_dir_all(out_dir)?;
    rec.write_csv(BufWriter::new(File::create(out_dir.join(format!("{name}.csv")))?))?;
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

fn try_main() -> AnyResult<()> {
    let mut session = DEFAULT_SESSION.to_string();
    let mut car_file = DEFAULT_CAR.to_string();
    let mut variants = Vec::new();
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        match a.as_str() {
            "--car" => car_file = args.next().ok_or("--car needs a file")?,
            "--variant" => variants.push(args.next().ok_or("--variant needs a name")?),
            _ => session = a,
        }
    }
    if variants.is_empty() {
        variants.push("baseline".into());
    }
    let inputs = load_inputs(Path::new(&session))?;
    let def = CarDefinition::load(Path::new("data"), &car_file)?;
    println!("replaying {session}: {:.0} s of inputs\n", inputs.time.last().copied().unwrap_or(0.0));
    for v in &variants {
        run(&inputs, &variant(&def, v)?, v, Path::new("out/ffb-replay"))?;
        println!();
    }
    Ok(())
}
