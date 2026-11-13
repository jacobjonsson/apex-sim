//! Headless tire test rig, the software equivalent of a flat-track tire tester.
//!
//! Usage: tire-rig [TIRE_TOML] [WHEEL_TOML] [OUT_DIR]
//!
//! Writes one CSV per test into OUT_DIR (default `out/tire-rig`):
//!   lateral_sweep.csv       Fy vs slip angle at several loads
//!   longitudinal_sweep.csv  Fx vs slip ratio at several loads
//!   aligning_sweep.csv      Mz and pneumatic trail vs slip angle
//!   combined.csv            Fx/Fy vs slip ratio at several slip angles
//!   transient.csv           step steer at 1 kHz through the relaxation lag
//!   lockup.csv              quarter car: 20 m/s, brakes locked, to a stop
//!   launch.csv              quarter car: standing start just under traction limit
//!   thermal.csv             temperatures, pressure and grip: a cold tire
//!                           warmed by sustained cornering, overheated by
//!                           sliding at the peak, cooled on a straight

use apex_core::clock::FixedStep;
use apex_core::telemetry::{Channel, Recorder};
use apex_tire::thermal::ZERO_CELSIUS;
use apex_tire::{MagicFormula, SlipLag, ThermalState, Tire, TireInput};
use apex_vehicle::quarter_car::QuarterCar;
use apex_vehicle::{Wheel, WheelInput, WheelParams};
use std::sync::Arc;
use std::error::Error;
use std::fs::{self, File};
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

const DEFAULT_TIRE: &str = "data/tires/ff1600_front_placeholder.toml";
const DEFAULT_WHEEL: &str = "data/wheels/ff1600_front_placeholder.toml";
const DEFAULT_OUT: &str = "out/tire-rig";
/// FF1600 with driver, per corner [kg].
const CORNER_MASS: f64 = 140.0;
const LOAD_FACTORS: [f64; 4] = [0.5, 1.0, 1.5, 2.0];

fn main() -> ExitCode {
    let mut args = std::env::args().skip(1);
    let tire_path = PathBuf::from(args.next().unwrap_or_else(|| DEFAULT_TIRE.into()));
    let wheel_path = PathBuf::from(args.next().unwrap_or_else(|| DEFAULT_WHEEL.into()));
    let out_dir = PathBuf::from(args.next().unwrap_or_else(|| DEFAULT_OUT.into()));
    match run(&tire_path, &wheel_path, &out_dir) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("tire-rig: {e}");
            ExitCode::FAILURE
        }
    }
}

fn run(tire_path: &Path, wheel_path: &Path, out_dir: &Path) -> Result<(), Box<dyn Error>> {
    let read = |p: &Path| fs::read_to_string(p).map_err(|e| format!("reading {}: {e}", p.display()));
    let full_tire = Arc::new(Tire::from_toml_str(&read(tire_path)?)?);
    let wheel_params = WheelParams::from_toml_str(&read(wheel_path)?)?;
    let tire = full_tire.mf.clone();
    fs::create_dir_all(out_dir)?;
    println!("tire: {}  (Fz0 = {} N)\n", tire_path.display(), tire.nominal_load);

    let loads = LOAD_FACTORS.map(|f| f * tire.nominal_load);
    save(&lateral_sweep(&tire, &loads), out_dir, "lateral_sweep.csv")?;
    save(&longitudinal_sweep(&tire, &loads), out_dir, "longitudinal_sweep.csv")?;
    save(&aligning_sweep(&tire, &loads), out_dir, "aligning_sweep.csv")?;
    save(&combined(&tire), out_dir, "combined.csv")?;
    save(&transient(&tire), out_dir, "transient.csv")?;

    let new_car = |vx| QuarterCar::new(Wheel::new(Arc::clone(&full_tire), wheel_params.clone()), CORNER_MASS, vx);
    save(&lockup(new_car(20.0)), out_dir, "lockup.csv")?;
    save(&launch(new_car(0.0)), out_dir, "launch.csv")?;
    save(&thermal(Wheel::new(Arc::clone(&full_tire), wheel_params.clone())), out_dir, "thermal.csv")?;

    println!("\nwrote CSVs to {}", out_dir.display());
    Ok(())
}

fn save(rec: &Recorder, dir: &Path, name: &str) -> Result<(), Box<dyn Error>> {
    rec.write_csv(BufWriter::new(File::create(dir.join(name))?))?;
    Ok(())
}

/// Evenly spaced samples from `lo` to `hi` inclusive.
fn range(lo: f64, hi: f64, n: usize) -> impl Iterator<Item = f64> {
    (0..n).map(move |i| lo + (hi - lo) * i as f64 / (n - 1) as f64)
}

/// Prints the peak of each force column (column 0 is the sweep variable).
fn report_peaks(title: &str, rec: &Recorder, loads: &[f64], x_label: &str) {
    println!("{title}");
    let x: Vec<f64> = rec.column(0).collect();
    for (i, fz) in loads.iter().enumerate() {
        let (at, f) = x
            .iter()
            .zip(rec.column(i + 1))
            .fold((0.0, 0.0), |best, (&xv, f)| if f > best.1 { (xv, f) } else { best });
        println!("  Fz {fz:6.0} N: peak {f:7.0} N  mu {:.3}  at {x_label} {at:.2}", f / fz);
    }
}

fn lateral_sweep(tire: &MagicFormula, loads: &[f64]) -> Recorder {
    let mut ch = vec![Channel::new("slip_angle", "deg")];
    ch.extend(loads.iter().map(|fz| Channel::new(format!("fy_fz{fz:.0}"), "N")));
    let mut rec = Recorder::new(ch);
    for a in range(-15.0, 15.0, 301) {
        let mut row = vec![a];
        row.extend(loads.iter().map(|&fz| tire.pure_lateral(fz, a.to_radians(), 0.0)));
        rec.record(&row);
    }
    report_peaks("pure lateral:", &rec, loads, "deg");
    rec
}

fn longitudinal_sweep(tire: &MagicFormula, loads: &[f64]) -> Recorder {
    let mut ch = vec![Channel::new("slip_ratio", "%")];
    ch.extend(loads.iter().map(|fz| Channel::new(format!("fx_fz{fz:.0}"), "N")));
    let mut rec = Recorder::new(ch);
    for k in range(-40.0, 40.0, 321) {
        let mut row = vec![k];
        row.extend(loads.iter().map(|&fz| tire.pure_longitudinal(fz, k / 100.0, 0.0)));
        rec.record(&row);
    }
    report_peaks("pure longitudinal:", &rec, loads, "%");
    rec
}

/// Mz and pneumatic trail vs slip angle. Mz is restoring (negative for
/// positive alpha); the summary compares where |Mz| and Fy peak, since the
/// gap between them is the steering's early warning of the grip limit.
fn aligning_sweep(tire: &MagicFormula, loads: &[f64]) -> Recorder {
    let mut ch = vec![Channel::new("slip_angle", "deg")];
    ch.extend(loads.iter().map(|fz| Channel::new(format!("mz_fz{fz:.0}"), "N m")));
    ch.extend(loads.iter().map(|fz| Channel::new(format!("trail_fz{fz:.0}"), "mm")));
    let mut rec = Recorder::new(ch);
    for a in range(-15.0, 15.0, 301) {
        let r = a.to_radians();
        let mut row = vec![a];
        row.extend(loads.iter().map(|&fz| tire.pure_aligning(fz, r, 0.0)));
        row.extend(loads.iter().map(|&fz| tire.pneumatic_trail(fz, r, 0.0) * 1e3));
        rec.record(&row);
    }

    println!("aligning moment:");
    let alphas: Vec<f64> = range(0.0, 15.0, 1501).collect();
    let peak = |f: &dyn Fn(f64) -> f64| {
        alphas.iter().map(|&a| (a, f(a.to_radians()).abs())).fold((0.0, 0.0), |b, x| if x.1 > b.1 { x } else { b })
    };
    for &fz in loads {
        let (mz_at, mz) = peak(&|r| tire.pure_aligning(fz, r, 0.0));
        let (fy_at, _) = peak(&|r| tire.pure_lateral(fz, r, 0.0));
        println!(
            "  Fz {fz:6.0} N: trail {:4.1} mm, peak |Mz| {mz:5.1} N m at {mz_at:.2} deg (Fy peaks at {fy_at:.2} deg)",
            tire.pneumatic_trail(fz, 0.0, 0.0) * 1e3
        );
    }
    rec
}

fn combined(tire: &MagicFormula) -> Recorder {
    let alphas: [f64; 5] = [0.0, 2.0, 4.0, 6.0, 8.0];
    let fz = tire.nominal_load;
    let mut ch = vec![Channel::new("slip_ratio", "%")];
    for a in alphas {
        ch.push(Channel::new(format!("fx_a{a}"), "N"));
        ch.push(Channel::new(format!("fy_a{a}"), "N"));
        ch.push(Channel::new(format!("mz_a{a}"), "N m"));
    }
    let mut rec = Recorder::new(ch);
    for k in range(-30.0, 30.0, 241) {
        let mut row = vec![k];
        for a in alphas {
            let f = tire.forces(&TireInput {
                fz,
                slip_angle: a.to_radians(),
                slip_ratio: k / 100.0,
                camber: 0.0,
                ..Default::default()
            });
            row.extend([f.fx, f.fy, f.mz]);
        }
        rec.record(&row);
    }
    rec
}

fn quarter_car_channels() -> Vec<Channel> {
    vec![
        Channel::new("time", "s"),
        Channel::new("speed", "m/s"),
        Channel::new("wheel_speed", "m/s"),
        Channel::new("slip_ratio", "-"),
        Channel::new("fx", "N"),
        Channel::new("accel", "g"),
    ]
}

/// Runs the quarter car at 1 kHz for `seconds` with fixed torques.
fn run_quarter_car(mut car: QuarterCar, drive: f64, brake: f64, seconds: f64) -> Recorder {
    let dt = FixedStep::from_rate_hz(1000, 1).dt();
    let steps = (seconds / dt).round() as usize;
    let mut rec = Recorder::with_capacity(quarter_car_channels(), steps);
    for i in 0..steps {
        let out = car.step(drive, brake, dt);
        rec.record(&[
            (i + 1) as f64 * dt,
            car.vx,
            car.wheel.omega() * out.effective_radius,
            out.slip_ratio,
            out.forces.fx,
            out.forces.fx / car.mass / 9.81,
        ]);
    }
    rec
}

/// Index of the first row where `pred` holds for channel `ch`.
fn first_row(rec: &Recorder, ch: &str, pred: impl Fn(f64) -> bool) -> Option<usize> {
    rec.column(rec.channel_index(ch).expect("channel exists")).position(pred)
}

fn lockup(car: QuarterCar) -> Recorder {
    const BRAKE: f64 = 5000.0; // N m, far beyond what the tire can react
    let rec = run_quarter_car(car, 0.0, BRAKE, 4.0);
    let time = |i: usize| rec.row(i)[0];
    let lock = first_row(&rec, "wheel_speed", |w| w == 0.0);
    let stop = first_row(&rec, "speed", |v| v <= 0.0);
    let dt = time(0);
    let distance: f64 = rec.column(1).take(stop.unwrap_or(rec.rows())).map(|v| v.max(0.0) * dt).sum();
    let tail_max = rec.column(1).skip(rec.rows() - 1000).map(f64::abs).fold(0.0, f64::max);
    println!(
        "lock-up from 20 m/s: wheel locked after {:.0} ms, stopped after {:.2} s in {distance:.1} m, \
         residual motion in last 1 s {:.1} mm/s",
        lock.map_or(f64::NAN, |i| time(i) * 1e3),
        stop.map_or(f64::NAN, time),
        tail_max * 1e3
    );
    rec
}

fn launch(car: QuarterCar) -> Recorder {
    // Just under the traction limit (~515 N m for this load). Excess torque
    // with no engine to limit it just spins the wheel up without bound; that
    // case is covered by the wheel tests and comes back with the drivetrain.
    const DRIVE: f64 = 450.0;
    let rec = run_quarter_car(car, DRIVE, 0.0, 2.0);
    let at = |t: f64| rec.row(((t / rec.row(0)[0]).round() as usize).min(rec.rows()) - 1).to_vec();
    let peak_g = rec.column(5).fold(0.0, f64::max);
    for t in [0.5, 1.0, 2.0] {
        let r = at(t);
        println!(
            "launch t={t:.1} s: speed {:5.2} m/s, wheel {:5.2} m/s, slip {:.2}, accel {:.2} g",
            r[1], r[2], r[3], r[5]
        );
    }
    println!("launch peak accel {peak_g:.3} g");
    rec
}

/// Step steer at speed through the relaxation lag, stepped at the physics rate.
fn transient(tire: &MagicFormula) -> Recorder {
    const SPEED: f64 = 30.0; // m/s
    const SIGMA: f64 = 0.4; // m, placeholder relaxation length
    const STEP_AT: f64 = 0.2; // s
    const STEP_DEG: f64 = 4.0;

    let clock = FixedStep::from_rate_hz(1000, 1);
    let dt = clock.dt();
    let mut lag = SlipLag::new(SIGMA);
    let mut rec = Recorder::new(vec![
        Channel::new("time", "s"),
        Channel::new("slip_angle_kinematic", "deg"),
        Channel::new("slip_angle_effective", "deg"),
        Channel::new("fy", "N"),
        Channel::new("mz", "N m"),
    ]);

    let steps = (1.0 / dt).round() as u64;
    let mut t63 = None;
    for tick in 0..=steps {
        let t = tick as f64 * dt;
        let target = if t >= STEP_AT { STEP_DEG.to_radians() } else { 0.0 };
        let eff = lag.step(target, SPEED, dt);
        let fy = tire.pure_lateral(tire.nominal_load, eff, 0.0);
        let mz = tire.pure_aligning(tire.nominal_load, eff, 0.0);
        rec.record(&[t, target.to_degrees(), eff.to_degrees(), fy, mz]);
        if t63.is_none() && eff >= 0.632 * STEP_DEG.to_radians() {
            t63 = Some(t - STEP_AT);
        }
    }

    println!(
        "transient: {STEP_DEG} deg step at {SPEED} m/s, sigma {SIGMA} m -> 63% after {:.1} ms (theory {:.1} ms)",
        t63.unwrap_or(f64::NAN) * 1e3,
        SIGMA / SPEED * 1e3
    );
    rec
}

/// Temperatures and grip through a stint on the flat track: the tire at the
/// nominal load rolling at 25 m/s from 20 degC, held at a slip angle per
/// phase. Fy is the force at that slip angle (not the peak); `grip` is the
/// thermal factor on the peak.
fn thermal(mut wheel: Wheel) -> Recorder {
    const SPEED: f64 = 25.0;
    /// (name, slip angle [deg], duration [s])
    const PHASES: [(&str, f64, f64); 4] = [
        ("warm-up, 2 deg", 2.0, 240.0),
        ("overheat at the peak, 7 deg", 7.0, 60.0),
        ("straight, 0 deg", 0.0, 60.0),
        ("back to 2 deg", 2.0, 60.0),
    ];
    let dt = FixedStep::from_rate_hz(1000, 1).dt();
    let fz = wheel.tire().mf.nominal_load;
    let th = wheel.tire().thermal;
    wheel.set_thermal(ThermalState::uniform(wheel.ambient().air));
    wheel.set_rolling(SPEED, fz);
    let mut rec = Recorder::new(vec![
        Channel::new("time", "s"),
        Channel::new("slip_angle", "deg"),
        Channel::new("surface", "degC"),
        Channel::new("carcass", "degC"),
        Channel::new("gas", "degC"),
        Channel::new("pressure", "kPa"),
        Channel::new("grip", "-"),
        Channel::new("fy", "N"),
        Channel::new("slip_power", "W"),
    ]);
    println!(
        "\nthermal: Fz {fz:.0} N at {SPEED} m/s from {:.0} degC (optimum surface {:.0} degC, {:.0} kPa hot)",
        wheel.ambient().air - ZERO_CELSIUS,
        th.optimum_temperature_c,
        th.optimum_pressure_kpa
    );
    println!("  {:>5}  {:>5}  {:>7} {:>7} {:>5}  {:>8}  {:>6}  {:>6}  {:>6}", "t s", "alpha", "surface", "carcass", "gas", "pressure", "grip", "Fy N", "P kW");
    let mut t = 0.0;
    let mut first_fy = None;
    for (name, alpha_deg, seconds) in PHASES {
        println!("  -- {name}");
        let vy = -SPEED * alpha_deg.to_radians().tan();
        let steps = (seconds / dt).round() as usize;
        let mut peak_grip: f64 = 0.0;
        for i in 1..=steps {
            let out = wheel.step(&WheelInput { fz, vx: SPEED, vy, ..Default::default() }, dt);
            t += dt;
            peak_grip = peak_grip.max(out.thermal_grip);
            let s = *wheel.thermal();
            let c = |k: f64| k - ZERO_CELSIUS;
            let row = [t, alpha_deg, c(s.surface), c(s.carcass), c(s.gas), wheel.pressure() / 1e3, out.thermal_grip, out.forces.fy, out.slip_power];
            if i % 100 == 0 {
                rec.record(&row);
            }
            if i == 1000 && first_fy.is_none() {
                first_fy = Some(out.forces.fy);
            }
            let every = if seconds > 100.0 { 30_000 } else { 10_000 };
            if i % every == 0 || i == 1000 {
                println!(
                    "  {:5.0}  {:5.1}  {:7.1} {:7.1} {:5.1}  {:8.1}  {:6.3}  {:6.0}  {:6.2}",
                    row[0], row[1], row[2], row[3], row[4], row[5], row[6], row[7], row[8] / 1e3
                );
            }
        }
        if alpha_deg == 7.0 {
            println!("  peak grip in this phase {peak_grip:.3}, at its end {:.3}", th.grip(wheel.thermal()));
        }
    }
    rec
}
