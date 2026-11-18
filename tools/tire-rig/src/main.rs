//! Headless tire test rig, the software equivalent of a flat-track tire tester.
//!
//! Usage: tire-rig [TIRE_TOML] [WHEEL_TOML] [OUT_DIR] [--summary FILE]
//!        tire-rig report [TIRE_TOML] [WHEEL_TOML] [OUT_DIR]
//!        tire-rig fit [TIRE_TOML] [MAX_LOAD_FACTOR]
//!        tire-rig fit-brush [TIRE_TOML] [PATCH_LENGTH_FACTOR] [MAX_LOAD_FACTOR]
//!        tire-rig fit-friction [TIRE_TOML]
//!
//! `report` checks the tire's brush against its `[targets]`
//! (`apex_tire::targets`, APE-198): each target measured on the brush (and
//! on the MF for reference), pass / fail with value and margin, into
//! `out/tire-rig/<tire>/report.txt` with the sweeps (lateral.csv,
//! longitudinal.csv, load.csv, temperature.csv with a friction law). A
//! tire without targets gets a survey; one without a `[brush]` is fitted
//! first. Exits with failure when a target fails. `fit` fits the brush to
//! the targets (`apex_tire::target_fit`, which says what each target sets),
//! or to the MF when there are none (fit-brush, then fit-friction).
//!
//! Writes one CSV per test into OUT_DIR (default `out/tire-rig`):
//!   lateral_sweep.csv       Fy vs slip angle at several loads
//!   longitudinal_sweep.csv  Fx vs slip ratio at several loads
//!   aligning_sweep.csv      Mz and pneumatic trail vs slip angle
//!   combined.csv            Fx/Fy vs slip ratio at several slip angles
//!   transient.csv           step steer at 1 kHz through the wheel's
//!                           transient (MF, and the brush when the tire has one)
//!   lockup.csv              quarter car: 20 m/s, brakes locked, to a stop
//!   launch.csv              quarter car: standing start just under traction limit
//!   thermal.csv             temperatures, pressure and grip: a cold tire
//!                           warmed by sustained cornering, overheated by
//!                           sliding at the peak, cooled on a straight
//!
//! When the tire file has a `[brush]` section (`apex_tire::brush`) also:
//!   brush_vs_mf.csv         brush and MF Fy, Mz vs slip angle and Fx vs slip
//!                           ratio at several loads (the MF is the oracle)
//!   camber_brush.csv        brush and MF Fy vs slip angle at -3..3 deg camber
//!   lockup_brush.csv, launch_brush.csv   the quarter-car runs on the brush
//!   slope_brush.csv         quarter car parked on a 20 % slope, then
//!                           pulling away
//! and the cost of a wheel step on each model. When the brush has a
//! friction law (`[brush.friction]`, `apex_tire::friction`) also:
//!   temperature_sweep.csv   peak Fy, Fx against surface temperature at
//!                           several road speeds, with the old thermal
//!                           window (the regression target); prints the
//!                           working range (peak within 3 %)
//!   load_sweep.csv          peak mu against load: patch only, with flash
//!                           heating, with the pressure term
//!   history.csv             a sliding element's friction against the
//!                           distance it has slid (cold to hot)
//!   thermal_brush.csv       the thermal stint on the brush
//!
//! `fit-brush` prints a `[brush]` section's geometry fitted to the tire's
//! MF from 0.5 to MAX_LOAD_FACTOR x its nominal load on constant mu
//! (`apex_tire::brush_fit`; default patch length factor 1.0, load range to
//! 2 x; the AV-21 tires use 3). Then, for a tire with a friction law,
//! `fit-friction` keeps the file's brush and its friction law's shape and
//! prints the T_g that centres the working range on the law's reference
//! temperature, with mu_x, mu_y calibrated to the MF peaks there.

use apex_core::clock::FixedStep;
use apex_core::rig_summary::{RigSummary, quote};
use apex_core::telemetry::{Channel, Recorder};
use apex_tire::thermal::ZERO_CELSIUS;
use apex_tire::targets::{self, Targets, TuningTire};
use apex_tire::{brush_fit, target_fit};
use apex_tire::{Brush, BrushInput, BrushState, Carcass, FrictionLaw, MagicFormula, ThermalState, Tire, TireInput};
use apex_vehicle::quarter_car::QuarterCar;
use apex_vehicle::{TireModel, Wheel, WheelInput, WheelParams};
use std::sync::{Arc, Mutex};
use std::error::Error;
use std::fs::{self, File};
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

const DEFAULT_TIRE: &str = "data/tires/ff1600_front_placeholder.toml";
const DEFAULT_WHEEL: &str = "data/wheels/ff1600_front_placeholder.toml";
const DEFAULT_OUT: &str = "out/tire-rig";
/// FF1600 with driver, per corner [kg].
const CORNER_MASS: f64 = 140.0;
const LOAD_FACTORS: [f64; 4] = [0.5, 1.0, 1.5, 2.0];
/// Loads the brush is compared with the MF at (x Fz0): the FF1600's range
/// is to 2, the AV-21's (downforce) to 3.
const BRUSH_LOAD_FACTORS: [f64; 6] = [0.5, 1.0, 1.5, 2.0, 2.5, 3.0];
/// Camber angles the brush's camber thrust is compared at [deg].
const CAMBERS_DEG: [f64; 7] = [-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0];

/// The numbers `--summary FILE` writes (APE-372; `apex_core::rig_summary`),
/// gathered as the default run prints them.
static SUMMARY: Mutex<RigSummary> = Mutex::new(RigSummary { metrics: Vec::new() });

fn metric(name: impl Into<String>, unit: &str, value: f64) {
    if let Ok(mut s) = SUMMARY.lock() {
        s.add(name, unit, value);
    }
}

fn main() -> ExitCode {
    // `--summary FILE` anywhere: the default run's numbers as JSON.
    let mut all: Vec<String> = std::env::args().skip(1).collect();
    let summary = match all.iter().position(|a| a == "--summary") {
        Some(i) if i + 1 < all.len() => {
            let path = PathBuf::from(all.remove(i + 1));
            all.remove(i);
            Some(path)
        }
        Some(_) => {
            eprintln!("tire-rig: --summary needs a file");
            return ExitCode::FAILURE;
        }
        None => None,
    };
    let mut args = all.into_iter().peekable();
    let result = if args.peek().map(String::as_str) == Some("report") {
        args.next();
        let tire_path = PathBuf::from(args.next().unwrap_or_else(|| DEFAULT_TIRE.into()));
        // "-" (or empty) for the default wheel, to give an OUT_DIR.
        let wheel_path = args.next().filter(|w| !w.is_empty() && w != "-").map(PathBuf::from);
        let out_dir = args.next().map(PathBuf::from);
        report(&tire_path, wheel_path.as_deref(), out_dir.as_deref())
    } else if args.peek().map(String::as_str) == Some("fit") {
        args.next();
        let tire_path = PathBuf::from(args.next().unwrap_or_else(|| DEFAULT_TIRE.into()));
        match args.next().map_or(Ok(2.0), |f| f.parse::<f64>().map_err(|e| format!("max load factor {f:?}: {e}"))) {
            Ok(max_load) => fit(&tire_path, max_load),
            Err(e) => Err(e.into()),
        }
    } else if args.peek().map(String::as_str) == Some("fit-friction") {
        args.next();
        fit_friction(&PathBuf::from(args.next().unwrap_or_else(|| DEFAULT_TIRE.into())))
    } else if args.peek().map(String::as_str) == Some("fit-brush") {
        args.next();
        let tire_path = PathBuf::from(args.next().unwrap_or_else(|| DEFAULT_TIRE.into()));
        let number = |what: &str, default: f64, arg: Option<String>| arg.map_or(Ok(default), |f| f.parse::<f64>().map_err(|e| format!("{what} {f:?}: {e}")));
        let factor = number("patch length factor", 1.0, args.next());
        let max_load = number("max load factor", 2.0, args.next());
        factor.and_then(|c| max_load.map(|m| (c, m))).map_err(Into::into).and_then(|(c, m)| fit_brush(&tire_path, c, m))
    } else {
        let tire_path = PathBuf::from(args.next().unwrap_or_else(|| DEFAULT_TIRE.into()));
        let wheel_path = PathBuf::from(args.next().unwrap_or_else(|| DEFAULT_WHEEL.into()));
        let out_dir = PathBuf::from(args.next().unwrap_or_else(|| DEFAULT_OUT.into()));
        let result = run(&tire_path, &wheel_path, &out_dir);
        if let Some(path) = &summary {
            let failure = result.as_ref().err().map(ToString::to_string);
            let s = SUMMARY.lock().map(|s| s.clone()).unwrap_or_default();
            let files = [("tire", quote(&tire_path.display().to_string())), ("wheel", quote(&wheel_path.display().to_string()))];
            match s.write(path, "tire-rig", None, failure.as_deref(), &files) {
                Ok(()) => println!("summary: {}", path.display()),
                Err(e) => eprintln!("tire-rig: writing {}: {e}", path.display()),
            }
        }
        result
    };
    match result {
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
    let new_wheel = |model: TireModel| {
        let mut w = Wheel::new(Arc::clone(&full_tire), wheel_params.clone());
        w.set_tire_model(model).expect("checked: the tire has a [brush] section");
        w
    };
    let brush = full_tire.brush;
    save(&transient(&new_wheel, brush.is_some()), out_dir, "transient.csv")?;

    let new_car = |model, vx| QuarterCar::new(new_wheel(model), CORNER_MASS, vx);
    save(&lockup(new_car(TireModel::MagicFormula, 20.0), "mf"), out_dir, "lockup.csv")?;
    save(&launch(new_car(TireModel::MagicFormula, 0.0), "mf"), out_dir, "launch.csv")?;
    let window = |w: &Wheel| w.tire().thermal.grip(w.thermal());
    save(&thermal(new_wheel(TireModel::MagicFormula), &window, "mf"), out_dir, "thermal.csv")?;

    if let Some(brush) = brush {
        let beta = brush.shape_compliance(full_tire.brush_half_length(tire.nominal_load));
        println!(
            "\nbrush model ({} cells, n {}, mu {} / {}, camber factor {}; at Fz0 beta x (stretch, bending) {:.3} / {:.3}, y (twist, bending) {:.3} / {:.3}):",
            brush.elements, brush.pressure_exponent, brush.friction_x, brush.friction_y, brush.camber_factor, beta[0][0], beta[0][1], beta[1][0], beta[1][1]
        );
        let brush_loads = BRUSH_LOAD_FACTORS.map(|f| f * tire.nominal_load);
        save(&brush_vs_mf(&full_tire, &brush, &brush_loads), out_dir, "brush_vs_mf.csv")?;
        save(&camber_brush(&full_tire, &brush), out_dir, "camber_brush.csv")?;
        print!("brush ");
        save(&lockup(new_car(TireModel::Brush, 20.0), "brush"), out_dir, "lockup_brush.csv")?;
        print!("brush ");
        save(&launch(new_car(TireModel::Brush, 0.0), "brush"), out_dir, "launch_brush.csv")?;
        save(&slope(new_wheel(TireModel::Brush)), out_dir, "slope_brush.csv")?;
        if let Some(law) = brush.friction {
            let (rec, curve) = temperature_sweep(&full_tire, &brush, &law);
            save(&rec, out_dir, "temperature_sweep.csv")?;
            save(&load_sweep(&full_tire, &brush, &law), out_dir, "load_sweep.csv")?;
            save(&history(&full_tire, &brush, &law), out_dir, "history.csv")?;
            // The brush's grip against surface temperature, from the sweep,
            // times the pressure factor: the equivalent of the MF's window.
            let grip = move |w: &Wheel| brush_fit::interpolate(&curve, w.thermal().surface - ZERO_CELSIUS) * w.tire().thermal.pressure_grip_of(w.thermal());
            print!("\nbrush");
            save(&thermal(new_wheel(TireModel::Brush), &grip, "brush"), out_dir, "thermal_brush.csv")?;
        }
        cost(&new_wheel);
    }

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
    let group = if title.contains("lateral") { "lateral" } else { "longitudinal" };
    let x: Vec<f64> = rec.column(0).collect();
    for (i, fz) in loads.iter().enumerate() {
        let (at, f) = x
            .iter()
            .zip(rec.column(i + 1))
            .fold((0.0, 0.0), |best, (&xv, f)| if f > best.1 { (xv, f) } else { best });
        println!("  Fz {fz:6.0} N: peak {f:7.0} N  mu {:.3}  at {x_label} {at:.2}", f / fz);
        metric(format!("{group}.fz_{fz:.0}.mu"), "-", f / fz);
        metric(format!("{group}.fz_{fz:.0}.peak_at"), if group == "lateral" { "deg" } else { "%" }, at);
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
        metric(format!("aligning.fz_{fz:.0}.trail"), "mm", tire.pneumatic_trail(fz, 0.0, 0.0) * 1e3);
        metric(format!("aligning.fz_{fz:.0}.mz_peak"), "N m", mz);
        metric(format!("aligning.fz_{fz:.0}.mz_peak_at"), "deg", mz_at);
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

fn lockup(car: QuarterCar, model: &str) -> Recorder {
    const BRAKE: f64 = 5000.0; // N m, far beyond what the tire can react
    let rec = run_quarter_car(car, 0.0, BRAKE, 4.0);
    let time = |i: usize| rec.value(i, 0);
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
    metric(format!("lockup.{model}.lock_time"), "ms", lock.map_or(f64::NAN, |i| time(i) * 1e3));
    metric(format!("lockup.{model}.distance"), "m", distance);
    rec
}

fn launch(car: QuarterCar, model: &str) -> Recorder {
    // Just under the traction limit (~515 N m for this load). Excess torque
    // with no engine to limit it just spins the wheel up without bound; that
    // case is covered by the wheel tests and comes back with the drivetrain.
    const DRIVE: f64 = 450.0;
    let rec = run_quarter_car(car, DRIVE, 0.0, 2.0);
    let at = |t: f64| rec.row(((t / rec.value(0, 0)).round() as usize).min(rec.rows()) - 1).collect::<Vec<_>>();
    let peak_g = rec.column(5).fold(0.0, f64::max);
    for t in [0.5, 1.0, 2.0] {
        let r = at(t);
        println!(
            "launch t={t:.1} s: speed {:5.2} m/s, wheel {:5.2} m/s, slip {:.2}, accel {:.2} g",
            r[1], r[2], r[3], r[5]
        );
    }
    println!("launch peak accel {peak_g:.3} g");
    metric(format!("launch.{model}.peak_accel"), "g", peak_g);
    rec
}

/// Step steer at speed through the wheel's transient, stepped at the
/// physics rate: the MF on its carcass-deflection lag (relaxation length
/// C / k) and, when the tire has one, the brush on its carcass (2a/3 + C / k
/// from the brush's own memory and the carcass). Isothermal. Both are
/// measured by their mean delay, the integral of (1 - Fy / Fy_steady) over
/// the distance rolled, which is the relaxation length of a first-order lag.
fn transient(new_wheel: &dyn Fn(TireModel) -> Wheel, with_brush: bool) -> Recorder {
    const SPEED: f64 = 30.0; // m/s
    const STEP_AT: f64 = 0.1; // s
    const STEP_DEG: f64 = 0.25; // small: the linear range, where relaxation length is defined
    let dt = FixedStep::from_rate_hz(1000, 1).dt();
    let models: &[TireModel] = if with_brush { &[TireModel::MagicFormula, TireModel::Brush] } else { &[TireModel::MagicFormula] };
    let mut ch = vec![Channel::new("time", "s"), Channel::new("slip_angle_kinematic", "deg")];
    ch.extend(models.iter().map(|m| Channel::new(format!("fy_{m}"), "N")));
    ch.extend(models.iter().map(|m| Channel::new(format!("mz_{m}"), "N m")));
    let mut rec = Recorder::new(ch);
    let mut wheels: Vec<Wheel> = models.iter().map(|&m| new_wheel(m)).collect();
    let fz = wheels[0].tire().mf.nominal_load;
    for w in &mut wheels {
        w.set_thermal_grip(false);
        w.set_rolling(SPEED, fz);
    }
    let steps = (0.8 / dt).round() as usize;
    let mut rows = Vec::with_capacity(steps);
    for tick in 0..=steps {
        let t = tick as f64 * dt;
        let alpha = if t >= STEP_AT { STEP_DEG.to_radians() } else { 0.0 };
        let input = WheelInput { fz, vx: SPEED, vy: -SPEED * alpha.tan(), ..Default::default() };
        let outs: Vec<_> = wheels.iter_mut().map(|w| w.step(&input, dt)).collect();
        let mut row = vec![t, alpha.to_degrees()];
        row.extend(outs.iter().map(|o| o.forces.fy));
        row.extend(outs.iter().map(|o| o.forces.mz));
        rec.record(&row);
        rows.push(row);
    }
    println!("transient: {STEP_DEG} deg step steer at {SPEED} m/s, Fz {fz:.0} N");
    let tire = wheels[0].tire();
    for (i, m) in models.iter().enumerate() {
        let steady = rows.last().expect("rows")[2 + i];
        let (mut delay, mut t63, mut before) = (0.0, None, 0.0);
        for row in rows.iter().filter(|r| r[0] >= STEP_AT) {
            // Trapezoids: the force before the step was zero.
            delay += (1.0 - 0.5 * (before + row[2 + i]) / steady) * SPEED * dt;
            before = row[2 + i];
            if t63.is_none() && row[2 + i] >= 0.632 * steady {
                t63 = Some(row[0] - STEP_AT);
            }
        }
        let s = &tire.structure;
        let theory = match m {
            TireModel::MagicFormula => tire.relaxation_length_y(fz, 0.0),
            TireModel::Brush => {
                let b = tire.brush.expect("brush");
                let carcass = Carcass { stiffness_x: s.longitudinal_carcass_stiffness, stiffness_y: s.lateral_carcass_stiffness, damping_x: 0.0, damping_y: 0.0 };
                b.relaxation_lengths(tire.brush_half_length(fz), &carcass)[1]
            }
        };
        println!(
            "  {m:>5}: relaxation length {:.3} m (theory {theory:.3} m), 63 % after {:.1} ms ({:.3} m), steady Fy {steady:.0} N",
            delay,
            t63.unwrap_or(f64::NAN) * 1e3,
            t63.unwrap_or(f64::NAN) * SPEED
        );
        metric(format!("transient.{m}.relaxation_length"), "m", delay);
        metric(format!("transient.{m}.t63"), "ms", t63.unwrap_or(f64::NAN) * 1e3);
    }
    rec
}

/// Brush against the MF in pure slip at several loads, steady state, no
/// camber: Fy and Mz over slip angle, Fx over slip ratio. Prints the error
/// up to the MF peaks (where the brush is fitted) and past them.
fn brush_vs_mf(tire: &Tire, brush: &Brush, loads: &[f64]) -> Recorder {
    let mf = &tire.mf;
    let mut ch = vec![Channel::new("slip_angle", "deg"), Channel::new("slip_ratio", "%")];
    for fz in loads {
        for (name, unit) in [("fy", "N"), ("mz", "N m"), ("fx", "N")] {
            ch.push(Channel::new(format!("{name}_mf_fz{fz:.0}"), unit));
            ch.push(Channel::new(format!("{name}_brush_fz{fz:.0}"), unit));
        }
    }
    let mut rec = Recorder::new(ch);
    for i in 0..=300 {
        let alpha = (-15.0 + 0.1 * i as f64).to_radians();
        let kappa = -0.4 + 0.8 * i as f64 / 300.0;
        let mut row = vec![alpha.to_degrees(), kappa * 100.0];
        for &fz in loads {
            let a = tire.brush_half_length(fz);
            let lat = brush.steady_state(fz, a, 0.0, alpha, 1.0).forces;
            let lon = brush.steady_state(fz, a, kappa, 0.0, 1.0).forces;
            row.extend([mf.pure_lateral(fz, alpha, 0.0), lat.fy, mf.pure_aligning(fz, alpha, 0.0), lat.mz]);
            row.extend([mf.pure_longitudinal(fz, kappa, 0.0), lon.fx]);
        }
        rec.record(&row);
    }

    println!("  steady state vs MF up to the MF peaks, error in % of the MF peak force (RMS / max):");
    println!("    as is: the brush as it is (with a friction law at its reference speed and temperature); shape: its peak");
    println!("    scaled to the MF peak at that load, what is left is stiffness and curve shape. C: slip stiffness vs MF");
    println!("    Kx, Ky; mu: the brush's peak force (mu Fz, or the law's peak) vs the MF peak. Past the peak: Fy at");
    println!("    12 deg, Fx locked.");
    println!(
        "  {:>6} {:>12} {:>12} {:>12} {:>12} {:>7} {:>7} {:>7} {:>7} {:>8} {:>8} {:>5} {:>11}",
        "Fz N", "Fy as is", "Fx as is", "Fy shape", "Fx shape", "Cx", "Cy", "mu x", "mu y", "Fy 12deg", "Fx -100%", "a mm", "trail mm"
    );
    let pct = |f: f64| 100.0 * f;
    for &fz in loads {
        let e = brush_fit::compare(tire, brush, fz);
        let shape = brush_fit::compare_shape(tire, brush, fz);
        let at = |f_brush: f64, f_mf: f64| 100.0 * (f_brush / f_mf - 1.0);
        let a = tire.brush_half_length(fz);
        let alpha = 12f64.to_radians();
        let fy = at(brush.steady_state(fz, a, 0.0, alpha, 1.0).forces.fy, mf.pure_lateral(fz, alpha, 0.0));
        let fx = at(brush.steady_state(fz, a, -1.0, 0.0, 1.0).forces.fx, mf.pure_longitudinal(fz, -1.0, 0.0));
        println!(
            "  {fz:>6.0} {:>5.1} /{:>5.1} {:>5.1} /{:>5.1} {:>5.1} /{:>5.1} {:>5.1} /{:>5.1} {:>+6.1}% {:>+6.1}% {:>+6.1}% {:>+6.1}% {fy:>+7.1}% {fx:>+7.1}% {:>5.1} {:>4.1} / {:.1}",
            pct(e.rms_y),
            pct(e.max_y),
            pct(e.rms_x),
            pct(e.max_x),
            pct(shape.rms_y),
            pct(shape.max_y),
            pct(shape.rms_x),
            pct(shape.max_x),
            pct(e.stiffness_x),
            pct(e.stiffness_y),
            pct(e.peak_x),
            pct(e.peak_y),
            a * 1e3,
            e.trail * 1e3,
            e.trail_mf * 1e3
        );
    }
    // Tremlett's contact length for racing tires, c_l = 0.056 Fz^0.7
    // (m, Fz in kN): a cross-check on the patch length.
    let fz = mf.nominal_load;
    println!(
        "  patch length at {fz:.0} N: {:.0} mm (Tremlett: {:.0} mm); trail column: brush / MF",
        2e3 * tire.brush_half_length(fz),
        56.0 * (fz / 1e3).powf(0.7)
    );
    rec
}

/// Quarter car parked on a 20 % slope, brake on, for 5 s; then the brake
/// off and twice the holding torque on, for 3 s.
fn slope(mut wheel: Wheel) -> Recorder {
    let dt = FixedStep::from_rate_hz(1000, 1).dt();
    let theta = 0.2f64.atan();
    let g = apex_vehicle::GRAVITY;
    let fz = CORNER_MASS * g * theta.cos();
    let downhill = CORNER_MASS * g * theta.sin();
    let torque = 2.0 * downhill * wheel.tire().loaded_radius(fz);
    let mut rec = Recorder::new(vec![Channel::new("time", "s"), Channel::new("position", "mm"), Channel::new("speed", "m/s"), Channel::new("fx", "N")]);
    let (mut vx, mut x) = (0.0, 0.0);
    let (mut at_2s, mut at_5s, mut lowest, mut moved_at) = (0.0, 0.0, 0.0f64, None);
    for i in 0..8000 {
        let t = (i + 1) as f64 * dt;
        let (drive, brake) = if t <= 5.0 { (0.0, 2000.0) } else { (torque, 0.0) };
        let out = wheel.step(&WheelInput { fz, vx, drive_torque: drive, brake_torque: brake, ..Default::default() }, dt);
        vx += (out.forces.fx - downhill) / CORNER_MASS * dt;
        x += vx * dt;
        rec.record(&[t, x * 1e3, vx, out.forces.fx]);
        if i + 1 == 2000 {
            at_2s = x;
        }
        if i + 1 == 5000 {
            at_5s = x;
            lowest = x;
        }
        if t > 5.0 {
            lowest = lowest.min(x);
            if moved_at.is_none() && vx > 1.0 {
                moved_at = Some(t - 5.0);
            }
        }
    }
    println!(
        "brush on a 20 % slope: settles {:.2} mm down the hill, creeps {:.4} mm from 2 to 5 s; pulling away (2 x holding torque) rolls back {:.2} mm, 1 m/s after {:.2} s, {vx:.2} m/s after 3 s",
        -at_2s * 1e3,
        (at_5s - at_2s) * 1e3,
        (at_5s - lowest) * 1e3,
        moved_at.unwrap_or(f64::NAN)
    );
    rec
}

/// Cost of one wheel step [us] on each model, in release builds: a wheel
/// at 30 m/s weaving through +-6 deg of slip and braking, at 1 kHz.
fn cost(new_wheel: &dyn Fn(TireModel) -> Wheel) {
    const STEPS: usize = 200_000;
    let dt = 1e-3;
    let mut per_step = Vec::new();
    for model in [TireModel::MagicFormula, TireModel::Brush] {
        let mut w = new_wheel(model);
        let fz = w.tire().mf.nominal_load;
        w.set_rolling(30.0, fz);
        let mut sink = 0.0;
        let start = Instant::now();
        for i in 0..STEPS {
            let phase = i as f64 * dt;
            let alpha = 6f64.to_radians() * (phase * 3.0).sin();
            let brake = if (phase * 0.5).fract() < 0.2 { 400.0 } else { 0.0 };
            let input = WheelInput { fz, vx: 30.0, vy: -30.0 * alpha.tan(), brake_torque: brake, drive_torque: 60.0, ..Default::default() };
            sink += w.step(&input, dt).forces.fy;
        }
        let us = start.elapsed().as_secs_f64() * 1e6 / STEPS as f64;
        std::hint::black_box(sink);
        per_step.push((model, us));
    }
    println!("cost per wheel step (contact, spin and temperatures):");
    for (model, us) in per_step {
        println!("  {model:>5}: {us:.3} us; 24 cars (96 wheels) {:.0} us per 1 kHz step ({:.1} % of it)", 96.0 * us, 96.0 * us / 10.0);
    }
}

/// Camber: brush and MF lateral force over slip angle at -3..3 deg camber,
/// nominal load. Prints the camber thrust at zero slip at 0.5, 1 and 2 x Fz0.
fn camber_brush(tire: &Tire, brush: &Brush) -> Recorder {
    let mf = &tire.mf;
    let fz0 = mf.nominal_load;
    let a = tire.brush_half_length(fz0);
    let mut ch = vec![Channel::new("slip_angle", "deg")];
    for g in CAMBERS_DEG {
        ch.push(Channel::new(format!("fy_mf_c{g}"), "N"));
        ch.push(Channel::new(format!("fy_brush_c{g}"), "N"));
    }
    let mut rec = Recorder::new(ch);
    for i in 0..=200 {
        let alpha = (-10.0 + 0.1 * i as f64).to_radians();
        let mut row = vec![alpha.to_degrees()];
        for g in CAMBERS_DEG {
            let gamma = g.to_radians();
            let input = BrushInput { camber: gamma, radius: mf.unloaded_radius, ..brush.reference_input(fz0, a, 0.0, alpha, 1.0) };
            row.extend([mf.pure_lateral(fz0, alpha, gamma), brush.steady(&input).forces.fy]);
        }
        rec.record(&row);
    }
    println!("  camber thrust at zero slip, brush / MF [N] (error):");
    for f in [0.5, 1.0, 2.0, 3.0] {
        let fz = f * fz0;
        let cells: Vec<String> = CAMBERS_DEG
            .iter()
            .filter(|g| **g != 0.0)
            .map(|g| {
                let (b, m) = brush_fit::camber_thrust(tire, brush, fz, g.to_radians());
                format!("{g:+.0} deg {b:+6.1} / {m:+6.1} ({:+3.0}%)", 100.0 * (b / m - 1.0))
            })
            .collect();
        println!("    Fz {fz:5.0} N: {}", cells.join(", "));
    }
    rec
}

/// Print the friction law's T_g and mu_x, mu_y fitted to the tire's MF
/// (`brush_fit::centre_window`), keeping the rest of its brush.
fn fit_friction(tire_path: &Path) -> Result<(), Box<dyn Error>> {
    let text = fs::read_to_string(tire_path).map_err(|e| format!("reading {}: {e}", tire_path.display()))?;
    let tire = Tire::from_toml_str(&text)?;
    let brush = tire.brush.ok_or("the tire has no [brush] section")?;
    let law = brush.friction.ok_or("the brush has no [brush.friction] section")?;
    let b = brush_fit::centre_window(&tire, &brush);
    let fitted = b.friction.expect("kept");
    let (pk, lo, hi) = brush_fit::lateral_working_range(&tire, &b);
    println!("# {}: working range (Fy within 3 %) {lo:.1} - {hi:.1} degC ({:.1} K), peak at {pk:.0} degC", tire_path.display(), hi - lo);
    println!("glass_temperature_c = {:.1}   # was {:.1}", fitted.glass_temperature_c, law.glass_temperature_c);
    println!("friction_x = {:.3}   # was {:.3}", b.friction_x, brush.friction_x);
    println!("friction_y = {:.3}   # was {:.3}", b.friction_y, brush.friction_y);
    let fz = tire.mf.nominal_load;
    println!("# against the MF up to the peaks, % of the MF peak force: shape (the brush's peak scaled to the MF's) RMS / max, as is RMS / max, peak x y vs MF:");
    for f in LOAD_FACTORS {
        let s = brush_fit::compare_shape(&tire, &b, f * fz);
        let e = brush_fit::compare(&tire, &b, f * fz);
        println!(
            "#   {:5.0} N: {:4.1} / {:4.1}, {:4.1} / {:4.1}, {:+5.1} {:+5.1}",
            f * fz,
            s.rms() * 100.0,
            s.max() * 100.0,
            e.rms() * 100.0,
            e.max() * 100.0,
            e.peak_x * 100.0,
            e.peak_y * 100.0
        );
    }
    // Quick look: the window's flanks, past the peak, load.
    let temps: Vec<f64> = (0..=40).map(|i| -10.0 + 4.0 * i as f64).collect();
    let curve = brush_fit::temperature_curve(&tire, &b, fz, true, fitted.reference_speed, &temps);
    let centre = 0.5 * (lo + hi);
    let peak = brush_fit::interpolate(&curve, pk);
    let rel = |d: f64| brush_fit::interpolate(&curve, centre + d) / peak;
    println!("# Fy relative to the peak at the centre -45 / -25 / +25 / +45 K: {:.3} / {:.3} / {:.3} / {:.3}", rel(-45.0), rel(-25.0), rel(25.0), rel(45.0));
    let a = tire.brush_half_length(fz);
    let peak_y = brush_fit::brush_peak(&b, a, fz, true, fitted.reference_speed, fitted.reference_temperature());
    let fy12 = b.steady_state(fz, a, 0.0, 12f64.to_radians(), 1.0).forces.fy;
    let locked = b.steady_state(fz, a, -1.0, 0.0, 1.0).forces.fx;
    let side = b.steady_state(fz, a, 0.0, 80f64.to_radians(), 1.0).forces.fy;
    println!(
        "# peak Fy at {:.1} deg; Fy at 12 deg {:+.1} % of the peak (MF {:+.1} %); locked mu {:.3} (MF {:.3}); 80 deg mu {:.3}",
        peak_y.0.to_degrees(),
        100.0 * (fy12 / peak_y.1 - 1.0),
        100.0 * (tire.mf.pure_lateral(fz, 12f64.to_radians(), 0.0) / tire.mf.peak_lateral(fz, 0.0) - 1.0),
        -locked / fz,
        -tire.mf.pure_longitudinal(fz, -1.0, 0.0) / fz,
        side / fz
    );
    let mu = |f: f64| brush_fit::brush_peak(&b, tire.brush_half_length(f * fz), f * fz, true, fitted.reference_speed, fitted.reference_temperature()).1 / (f * fz);
    let (m0, m1, m2) = (mu(0.5), mu(1.0), mu(2.0));
    println!("# peak mu_y at 0.5 / 1 / 2 x Fz0: {m0:.3} / {m1:.3} / {m2:.3}: {:.1} % and {:.1} % per doubling", 100.0 * (1.0 - m1 / m0), 100.0 * (1.0 - m2 / m1));
    Ok(())
}

/// Print a `[brush]` section's geometry fitted to the tire's MF from 0.5 to
/// `max_load_factor` x its nominal load, on constant mu (a friction law in
/// the file is kept as it is: `fit-friction` refits it on this geometry).
fn fit_brush(tire_path: &Path, patch_length_factor: f64, max_load_factor: f64) -> Result<(), Box<dyn Error>> {
    let text = fs::read_to_string(tire_path).map_err(|e| format!("reading {}: {e}", tire_path.display()))?;
    let tire = Tire::from_toml_str(&text)?;
    let elements = tire.brush.map_or(30, |b| b.elements);
    let b = brush_fit::fit_geometry(&tire, patch_length_factor, elements, max_load_factor);
    let fz = tire.mf.nominal_load;
    let a = patch_length_factor * tire.contact_half_length(fz);
    let loads = brush_fit::fit_loads(&tire, max_load_factor);
    let (rms, max) = brush_fit::shape_error(&tire, &b, &loads);
    let beta = b.shape_compliance(a);
    let e = brush_fit::compare(&tire, &b, fz);
    println!(
        "# {} fitted from {:.0} to {:.0} N (Fz0 {fz:.0} N, a {:.1} mm): shape RMS {:.1} %, max {:.1} % of the peak force up to the peaks",
        tire_path.display(),
        loads[0],
        loads[loads.len() - 1],
        a * 1e3,
        rms * 100.0,
        max * 100.0
    );
    println!(
        "# at Fz0: beta x (stretch, bending) {:.3} / {:.3}, y (twist, bending) {:.3} / {:.3}; trail at zero slip {:.1} mm (MF {:.1} mm)",
        beta[0][0],
        beta[0][1],
        beta[1][0],
        beta[1][1],
        e.trail * 1e3,
        e.trail_mf * 1e3
    );
    print_brush(&b);
    if tire.brush.is_some_and(|b| b.friction.is_some()) {
        println!("# keep the file's [brush.friction]; `tire-rig fit-friction` then refits its Tg and mu_x, mu_y on this geometry");
    }
    println!("# load N: shape RMS / max %, as is RMS / max %, C_x C_y vs MF %, mu x y vs MF peak %");
    for f in BRUSH_LOAD_FACTORS {
        let s = brush_fit::compare_shape(&tire, &b, f * fz);
        let e = brush_fit::compare(&tire, &b, f * fz);
        println!(
            "# {:5.0}: {:4.1} / {:4.1}, {:4.1} / {:4.1}, {:+5.1} {:+5.1}, {:+5.1} {:+5.1}",
            f * fz,
            s.rms() * 100.0,
            s.max() * 100.0,
            e.rms() * 100.0,
            e.max() * 100.0,
            e.stiffness_x * 100.0,
            e.stiffness_y * 100.0,
            e.peak_x * 100.0,
            e.peak_y * 100.0
        );
    }
    Ok(())
}

/// A `[brush]` section's parameters, as a tire file holds them.
fn print_brush(b: &Brush) {
    println!("[brush]");
    println!("elements = {}", b.elements);
    println!("patch_length_factor = {:.3}", b.patch_length_factor);
    println!("pressure_exponent = {:.2}", b.pressure_exponent);
    println!("stiffness_x = {:.4e}", b.stiffness_x);
    println!("stiffness_y = {:.4e}", b.stiffness_y);
    println!("friction_x = {:.3}", b.friction_x);
    println!("friction_y = {:.3}", b.friction_y);
    if let Some(k) = b.stretch_stiffness {
        println!("stretch_stiffness = {k:.1}");
    }
    if let Some(k) = b.twist_stiffness {
        println!("twist_stiffness = {k:.1}");
    }
    if let Some(k) = b.bending_stiffness_x {
        println!("bending_stiffness_x = {k:.1}");
    }
    if let Some(k) = b.bending_stiffness_y {
        println!("bending_stiffness_y = {k:.1}");
    }
    println!("camber_factor = {:.4}", b.camber_factor);
}

fn read_tuning_tire(path: &Path) -> Result<TuningTire, Box<dyn Error>> {
    let text = fs::read_to_string(path).map_err(|e| format!("reading {}: {e}", path.display()))?;
    Ok(TuningTire::from_toml_str(&text).map_err(|e| format!("{}: {e}", path.display()))?)
}

/// `tire-rig fit`: the brush fitted to the tire's `[targets]`, or to its MF
/// when it has none (`apex_tire::target_fit`), printed as `[brush]` with
/// what each target set, then checked against the targets.
fn fit(tire_path: &Path, max_load_factor: f64) -> Result<(), Box<dyn Error>> {
    let t = read_tuning_tire(tire_path)?;
    let start = Instant::now();
    let fitted = target_fit::fit(&t, max_load_factor)?;
    let seconds = start.elapsed().as_secs_f64();
    let b = fitted.brush;
    println!("# {}: fitted in {seconds:.1} s", tire_path.display());
    for line in &fitted.mapping {
        println!("#   {line}");
    }
    print_brush(&b);
    if let Some(law) = b.friction {
        let file = t.brush.and_then(|b| b.friction).or(t.friction);
        println!("[brush.friction] # the law's shape as in the file; the fit set:");
        println!("glass_temperature_c = {:.1}   # file {:.1}", law.glass_temperature_c, file.map_or(f64::NAN, |l| l.glass_temperature_c));
        println!("pressure_sensitivity = {:.3}   # file {:.3}", law.pressure_sensitivity, file.map_or(f64::NAN, |l| l.pressure_sensitivity));
    }
    if let Some(k) = fitted.lateral_carcass_stiffness {
        let verb = if fitted.carcass_fitted { "set" } else { "suggested, not applied (fit_carcass = false)" };
        println!("# [structure] lateral_carcass_stiffness = {k:.0}   # {verb}; file {:.0}", t.structure.lateral_carcass_stiffness);
    }
    if let Some(targets) = t.targets.as_ref().filter(|tg| !tg.is_empty()) {
        let r = targets::report(&fitted.tire(&t), &b, targets);
        println!("\nthe fitted brush against the targets:\n{}", r.to_text());
    }
    Ok(())
}

/// `tire-rig report`: every target measured on the tire's brush (and its MF
/// when it has one), pass or fail; `report.txt` and the sweeps it measured
/// in OUT_DIR (default `out/tire-rig/<tire>`). A tire without `[targets]`
/// gets a survey (what the brush does); one without `[brush]` is fitted
/// first. With a wheel file (default: `data/wheels/<the tire file's name>`
/// when it exists) the relaxation length is also measured by a step steer.
fn report(tire_path: &Path, wheel_path: Option<&Path>, out_dir: Option<&Path>) -> Result<(), Box<dyn Error>> {
    let t = read_tuning_tire(tire_path)?;
    let stem = tire_path.file_stem().map_or("tire".into(), |s| s.to_string_lossy().into_owned());
    let out_dir = out_dir.map_or_else(|| Path::new(DEFAULT_OUT).join(&stem), Path::to_path_buf);
    fs::create_dir_all(&out_dir)?;
    let mut text = format!("tire-rig report: {} (Fz0 {:.0} N)\n", tire_path.display(), t.nominal_load);
    let (t, brush) = match t.brush {
        Some(b) => (t, b),
        None => {
            let fitted = target_fit::fit(&t, 2.0)?;
            text += "no [brush]: the brush fitted to the targets (`tire-rig fit`):\n";
            for line in &fitted.mapping {
                text += &format!("  {line}\n");
            }
            (fitted.tire(&t), fitted.brush)
        }
    };
    let (targets, survey) = match t.targets.clone().filter(|tg| !tg.is_empty()) {
        Some(tg) => (tg, false),
        None => (targets::survey(&t, brush.friction.is_some()), true),
    };
    let start = Instant::now();
    let r = targets::report(&t, &brush, &targets);
    let seconds = start.elapsed().as_secs_f64();
    text += &r.to_text();
    text += &format!("measured in {seconds:.2} s\n");

    // The relaxation length by a step steer through the wheel (the brush
    // model, on the carcass), against the formula the report uses.
    let default_wheel = Path::new("data/wheels").join(tire_path.file_name().unwrap_or_default());
    let wheel_path = wheel_path.map(Path::to_path_buf).or_else(|| default_wheel.exists().then_some(default_wheel));
    if let (Some(tire), Some(wp)) = (&t.tire, wheel_path) {
        let params = WheelParams::from_toml_str(&fs::read_to_string(&wp).map_err(|e| format!("reading {}: {e}", wp.display()))?)?;
        let tire = Arc::new(Tire { brush: Some(brush), ..tire.clone() });
        let loads: Vec<f64> = if targets.relaxation_length_y.is_empty() { vec![t.nominal_load] } else { targets.relaxation_length_y.iter().map(|e| e.load).collect() };
        text += &format!("\nstep steer through the wheel ({}), lateral relaxation length (mean delay) vs the formula above:\n", wp.display());
        for fz in loads {
            let mut w = Wheel::new(Arc::clone(&tire), params.clone());
            w.set_tire_model(TireModel::Brush)?;
            text += &format!("  Fz {fz:.0} N: step steer {:.3} m, formula {:.3} m\n", step_steer_relaxation(w, fz), targets::brush_relaxation_y(&t, &brush, fz));
        }
    }
    print!("{text}");
    fs::write(out_dir.join("report.txt"), &text)?;

    let mut loads: Vec<f64> = target_loads(&targets);
    loads.push(t.nominal_load);
    loads.sort_by(f64::total_cmp);
    loads.dedup();
    save(&report_lateral(&t, &brush, &loads), &out_dir, "lateral.csv")?;
    save(&report_longitudinal(&t, &brush, &loads), &out_dir, "longitudinal.csv")?;
    save(&report_load(&t, &brush), &out_dir, "load.csv")?;
    if brush.friction.is_some() {
        save(&report_temperature(&t, &brush), &out_dir, "temperature.csv")?;
    }
    println!("wrote report.txt and CSVs to {}", out_dir.display());
    if r.passed() || survey {
        Ok(())
    } else {
        Err(format!("{} of {} targets fail", r.failures(), r.checks.len()).into())
    }
}

/// Every load a per-load target is at.
fn target_loads(tg: &Targets) -> Vec<f64> {
    let mut loads: Vec<f64> = [&tg.peak_mu_y, &tg.peak_mu_x, &tg.peak_slip_angle_deg, &tg.peak_slip_ratio, &tg.cornering_stiffness, &tg.slip_stiffness, &tg.trail, &tg.camber_thrust_per_deg, &tg.locked_mu]
        .iter()
        .flat_map(|l| l.iter().map(|e| e.load))
        .chain(tg.relaxation_length_y.iter().map(|e| e.load))
        .chain(tg.mu_loss_per_doubling.iter().flat_map(|e| e.loads))
        .collect();
    loads.sort_by(f64::total_cmp);
    loads.dedup();
    loads
}

/// Lateral relaxation length by a 0.25 deg step steer at 30 m/s and load
/// `fz`: the mean delay, the integral of (1 - Fy / Fy_steady) over the
/// distance rolled (as `transient`).
fn step_steer_relaxation(mut wheel: Wheel, fz: f64) -> f64 {
    const SPEED: f64 = 30.0;
    let dt = FixedStep::from_rate_hz(1000, 1).dt();
    wheel.set_thermal_grip(false);
    wheel.set_rolling(SPEED, fz);
    let alpha = 0.25f64.to_radians();
    let forces: Vec<f64> = (0..800).map(|_| wheel.step(&WheelInput { fz, vx: SPEED, vy: -SPEED * alpha.tan(), ..Default::default() }, dt).forces.fy).collect();
    let steady = forces[forces.len() - 1];
    let mut before = 0.0;
    forces
        .iter()
        .map(|&f| {
            let d = (1.0 - 0.5 * (before + f) / steady) * SPEED * dt;
            before = f;
            d
        })
        .sum()
}

/// Fy and Mz against slip angle at `loads`, brush and MF (when there is one).
fn report_lateral(t: &TuningTire, brush: &Brush, loads: &[f64]) -> Recorder {
    let mf = t.mf();
    let mut ch = vec![Channel::new("slip_angle", "deg")];
    for fz in loads {
        ch.push(Channel::new(format!("fy_brush_fz{fz:.0}"), "N"));
        ch.push(Channel::new(format!("mz_brush_fz{fz:.0}"), "N m"));
        if mf.is_some() {
            ch.push(Channel::new(format!("fy_mf_fz{fz:.0}"), "N"));
            ch.push(Channel::new(format!("mz_mf_fz{fz:.0}"), "N m"));
        }
    }
    let mut rec = Recorder::new(ch);
    for deg in range(0.0, 15.0, 151) {
        let alpha = deg.to_radians();
        let mut row = vec![deg];
        for &fz in loads {
            let f = brush.steady_state(fz, t.half_length(brush, fz), 0.0, alpha, 1.0).forces;
            row.extend([f.fy, f.mz]);
            if let Some(m) = mf {
                row.extend([m.pure_lateral(fz, alpha, 0.0), m.pure_aligning(fz, alpha, 0.0)]);
            }
        }
        rec.record(&row);
    }
    rec
}

/// Fx against slip ratio, locked to +40 %, at `loads`.
fn report_longitudinal(t: &TuningTire, brush: &Brush, loads: &[f64]) -> Recorder {
    let mf = t.mf();
    let mut ch = vec![Channel::new("slip_ratio", "%")];
    for fz in loads {
        ch.push(Channel::new(format!("fx_brush_fz{fz:.0}"), "N"));
        if mf.is_some() {
            ch.push(Channel::new(format!("fx_mf_fz{fz:.0}"), "N"));
        }
    }
    let mut rec = Recorder::new(ch);
    for pct in range(-100.0, 40.0, 141) {
        let mut row = vec![pct];
        for &fz in loads {
            row.push(brush.steady_state(fz, t.half_length(brush, fz), pct / 100.0, 0.0, 1.0).forces.fx);
            if let Some(m) = mf {
                row.push(m.pure_longitudinal(fz, pct / 100.0, 0.0));
            }
        }
        rec.record(&row);
    }
    rec
}

/// Peak mu and where it peaks against load, 0.25 to 3 x Fz0.
fn report_load(t: &TuningTire, brush: &Brush) -> Recorder {
    let mf = t.mf();
    let mut ch = vec![Channel::new("fz", "N"), Channel::new("mu_y_brush", "-"), Channel::new("slip_angle_brush", "deg"), Channel::new("mu_x_brush", "-"), Channel::new("slip_ratio_brush", "-"), Channel::new("trail_brush", "m"), Channel::new("relaxation_y_brush", "m")];
    if mf.is_some() {
        ch.extend([Channel::new("mu_y_mf", "-"), Channel::new("mu_x_mf", "-"), Channel::new("trail_mf", "m")]);
    }
    let mut rec = Recorder::new(ch);
    for f in range(0.25, 3.0, 12) {
        let fz = f * t.nominal_load;
        let (alpha, fy) = targets::brush_peak(t, brush, fz, true);
        let (kappa, fx) = targets::brush_peak(t, brush, fz, false);
        let mut row = vec![fz, fy / fz, alpha.to_degrees(), fx / fz, kappa, targets::brush_trail(t, brush, fz), targets::brush_relaxation_y(t, brush, fz)];
        if let Some(m) = mf {
            row.extend([m.peak_lateral(fz, 0.0) / fz, m.peak_longitudinal(fz, 0.0) / fz, m.pneumatic_trail(fz, 0.0, 0.0)]);
        }
        rec.record(&row);
    }
    rec
}

/// Peak Fy at the nominal load against surface temperature (the working
/// range and warm-up), and relative to its peak.
fn report_temperature(t: &TuningTire, brush: &Brush) -> Recorder {
    let curve = targets::brush_temperature_curve(t, brush);
    let peak = curve.iter().map(|p| p.1).fold(0.0, f64::max);
    let mut rec = Recorder::new(vec![Channel::new("temperature", "degC"), Channel::new("fy_peak", "N"), Channel::new("fy_relative", "-")]);
    for (tc, fy) in curve {
        rec.record(&[tc, fy, fy / peak]);
    }
    rec
}

/// Temperatures and grip through a stint on the flat track: the tire at the
/// nominal load rolling at 25 m/s from 20 degC, held at a slip angle per
/// phase. Fy is the force at that slip angle (not the peak); `grip` is the
/// thermal factor on the peak.
/// `grip` is the tire's grip factor (relative peak force) in the wheel's
/// state: the thermal window on the MF, the friction law on the brush.
fn thermal(mut wheel: Wheel, grip: &dyn Fn(&Wheel) -> f64, model: &str) -> Recorder {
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
            let g = grip(&wheel);
            peak_grip = peak_grip.max(g);
            let s = *wheel.thermal();
            let c = |k: f64| k - ZERO_CELSIUS;
            let row = [t, alpha_deg, c(s.surface), c(s.carcass), c(s.gas), wheel.pressure() / 1e3, g, out.forces.fy, out.slip_power];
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
            println!("  peak grip in this phase {peak_grip:.3}, at its end {:.3}", grip(&wheel));
            metric(format!("thermal.{model}.overheat.peak_grip"), "-", peak_grip);
        }
        let phase = name.split(',').next().unwrap_or(name).replace([' ', '-'], "_");
        metric(format!("thermal.{model}.{phase}.surface_end"), "degC", wheel.thermal().surface - ZERO_CELSIUS);
        metric(format!("thermal.{model}.{phase}.grip_end"), "-", grip(&wheel));
    }
    rec
}

/// Peak Fy and Fx of the brush at the nominal load against surface
/// temperature, at the law's reference speed (and Fy at two more), against
/// the old thermal window. Returns the recorder and the relative peak Fy at
/// the reference speed against temperature [degC].
fn temperature_sweep(tire: &Tire, brush: &Brush, law: &FrictionLaw) -> (Recorder, Vec<(f64, f64)>) {
    let fz = tire.mf.nominal_load;
    let a = tire.brush_half_length(fz);
    let speeds = [10.0, law.reference_speed, 35.0];
    let temps: Vec<f64> = range(-10.0, 150.0, 161).collect();
    let mut ch = vec![Channel::new("temperature", "degC")];
    ch.extend(speeds.iter().map(|v| Channel::new(format!("fy_peak_v{v:.0}"), "N")));
    ch.push(Channel::new("fx_peak", "N"));
    ch.push(Channel::new("fy_relative", "-"));
    ch.push(Channel::new("fx_relative", "-"));
    ch.push(Channel::new("window", "-"));
    let mut rec = Recorder::new(ch);
    let mut rows = Vec::new();
    for &tc in &temps {
        let t = tc + ZERO_CELSIUS;
        let fy: Vec<f64> = speeds.iter().map(|&v| brush_fit::brush_peak(brush, a, fz, true, v, t).1).collect();
        let fx = brush_fit::brush_peak(brush, a, fz, false, law.reference_speed, t).1;
        rows.push((tc, fy, fx));
    }
    let fy_max: Vec<f64> = (0..speeds.len()).map(|j| rows.iter().map(|r| r.1[j]).fold(0.0, f64::max)).collect();
    let fx_max = rows.iter().map(|r| r.2).fold(0.0, f64::max);
    for (tc, fy, fx) in &rows {
        let mut row = vec![*tc];
        row.extend(fy.iter().copied());
        row.extend([*fx, fy[1] / fy_max[1], fx / fx_max, tire.thermal.temperature_grip(tc + ZERO_CELSIUS)]);
        rec.record(&row);
    }
    let curve = |j: usize| -> Vec<(f64, f64)> { rows.iter().map(|r| (r.0, if j < speeds.len() { r.1[j] / fy_max[j] } else { r.2 / fx_max })).collect() };
    let window: Vec<(f64, f64)> = temps.iter().map(|&tc| (tc, tire.thermal.temperature_grip(tc + ZERO_CELSIUS))).collect();
    let scale = 0.5 * (brush.friction_x + brush.friction_y);
    let proxy: Vec<(f64, f64)> = temps.iter().map(|&tc| (tc, law.temperature_grip(tc + ZERO_CELSIUS, scale))).collect();
    let mean_pressure = fz / (2.0 * a * law.contact_width);
    let flash = |v: f64| law.at(v, law.reference_temperature(), mean_pressure, scale).mean_flash_temperature();
    println!(
        "\nfriction law: Tg {:.1} degC, reference {:.0} degC at {:.0} m/s; hot flash temperature at the mean pressure ({:.0} kPa at {fz:.0} N): {:.0} K at 1 m/s, {:.0} K at 3 m/s, {:.0} K at 20 m/s",
        law.glass_temperature_c,
        law.reference_temperature_c,
        law.reference_speed,
        mean_pressure / 1e3,
        flash(1.0),
        flash(3.0),
        flash(20.0)
    );
    println!("temperature sweep, peak force at Fz {fz:.0} N against surface temperature; working range = within 3 % of the peak (Pirelli):");
    println!("  {:>18} {:>8} {:>15} {:>7}   relative to the peak, at the range's centre -45 / -25 / +25 / +45 K", "curve", "peak at", "working range", "width");
    let report = |name: &str, c: &[(f64, f64)]| {
        let (pk, lo, hi) = brush_fit::working_range(c);
        let centre = 0.5 * (lo + hi);
        let at = |d: f64| brush_fit::interpolate(c, centre + d) / brush_fit::interpolate(c, pk);
        println!(
            "  {name:>18} {pk:>6.0} C {lo:>6.1} - {hi:>5.1} {:>6.1} K   {:.3} / {:.3} / {:.3} / {:.3}",
            hi - lo,
            at(-45.0),
            at(-25.0),
            at(25.0),
            at(45.0)
        );
    };
    for (j, v) in speeds.iter().enumerate() {
        report(&format!("Fy brush {v:.0} m/s"), &curve(j));
    }
    report(&format!("Fx brush {:.0} m/s", law.reference_speed), &curve(speeds.len()));
    report("telemetry proxy", &proxy);
    report("old window (MF)", &window);
    (rec, curve(1))
}

/// The law with no flash heating (an infinitely conductive rubber).
fn without_flash(law: &FrictionLaw) -> FrictionLaw {
    FrictionLaw { conductivity: 1e30, ..*law }
}

/// Peak mu against load at the reference speed and temperature: the patch
/// alone (no flash heating, no pressure term), with flash heating, and with
/// the pressure term too (the file's law). "Per doubling" is the fall of
/// peak mu over a doubling of load, half to nominal and nominal to twice.
fn load_sweep(tire: &Tire, brush: &Brush, law: &FrictionLaw) -> Recorder {
    let fz0 = tire.mf.nominal_load;
    let factors = [0.5, 0.71, 1.0, 1.41, 2.0];
    let variants = [
        ("patch only", FrictionLaw { pressure_sensitivity: 0.0, ..without_flash(law) }),
        ("+ flash", FrictionLaw { pressure_sensitivity: 0.0, ..*law }),
        ("+ (p/p_ref)^-n", *law),
    ];
    let mut ch = vec![Channel::new("fz", "N"), Channel::new("mu_mf_y", "-"), Channel::new("mu_mf_x", "-")];
    for tag in ["patch", "flash", "pressure"] {
        ch.push(Channel::new(format!("mu_y_{tag}"), "-"));
        ch.push(Channel::new(format!("mu_x_{tag}"), "-"));
    }
    let mut rec = Recorder::new(ch);
    let mut table = vec![Vec::new(); variants.len()];
    for f in factors {
        let fz = f * fz0;
        let a = tire.brush_half_length(fz);
        let mut row = vec![fz, tire.mf.peak_lateral(fz, 0.0) / fz, tire.mf.peak_longitudinal(fz, 0.0) / fz];
        for (k, (_, l)) in variants.iter().enumerate() {
            let b = Brush { friction: Some(*l), ..*brush };
            let my = brush_fit::brush_peak(&b, a, fz, true, law.reference_speed, law.reference_temperature()).1 / fz;
            let mx = brush_fit::brush_peak(&b, a, fz, false, law.reference_speed, law.reference_temperature()).1 / fz;
            row.extend([my, mx]);
            table[k].push((my, mx));
        }
        rec.record(&row);
    }
    let fall = |lo: f64, hi: f64| 100.0 * (1.0 - hi / lo);
    let mf = &tire.mf;
    println!(
        "load sweep: peak mu at {:.0} degC, {:.0} m/s, and its fall per doubling of load ({:.0} -> {:.0} N, {:.0} -> {:.0} N):",
        law.reference_temperature_c,
        law.reference_speed,
        0.5 * fz0,
        fz0,
        fz0,
        2.0 * fz0
    );
    let line = |name: &str, y: [f64; 3], x: [f64; 3]| {
        println!(
            "  {name:>15}: mu_y {:.3} {:.3} {:.3}, fall {:>5.1} % {:>5.1} %;  mu_x {:.3} {:.3} {:.3}, fall {:>5.1} % {:>5.1} %",
            y[0],
            y[1],
            y[2],
            fall(y[0], y[1]),
            fall(y[1], y[2]),
            x[0],
            x[1],
            x[2],
            fall(x[0], x[1]),
            fall(x[1], x[2])
        );
    };
    let loads = [0.5 * fz0, fz0, 2.0 * fz0];
    line("MF", loads.map(|fz| mf.peak_lateral(fz, 0.0) / fz), loads.map(|fz| mf.peak_longitudinal(fz, 0.0) / fz));
    for (k, (name, _)) in variants.iter().enumerate() {
        let t = &table[k];
        line(name, [t[0].0, t[2].0, t[4].0], [t[0].1, t[2].1, t[4].1]);
    }
    rec
}

/// History: the brush at standstill (rigid carcass), every cell pushed
/// sideways at 1 m/s from rest, at three surface temperatures. Once the
/// bristles reach their limit they slide; the friction is cold at first and
/// turns hot over the first few tenths of a millimetre of sliding.
fn history(tire: &Tire, brush: &Brush, law: &FrictionLaw) -> Recorder {
    const PUSH: f64 = 1.0; // m/s
    let fz = tire.mf.nominal_load;
    let a = tire.brush_half_length(fz);
    let temps = [law.reference_temperature_c - 30.0, law.reference_temperature_c, law.reference_temperature_c + 30.0];
    let mut ch = vec![Channel::new("slid", "mm")];
    ch.extend(temps.iter().map(|t| Channel::new(format!("mu_y_{t:.0}C"), "-")));
    let mut rec = Recorder::new(ch);
    let dt = 2e-6;
    let mid = brush.elements / 2;
    let runs: Vec<Vec<(f64, f64)>> = temps
        .iter()
        .map(|&tc| {
            let mut state = BrushState::default();
            let input = BrushInput {
                fz,
                half_length: a,
                rolling_speed: 0.0,
                slip_velocity_x: 0.0,
                lateral_velocity: -PUSH,
                grip: 1.0,
                temperature: tc + ZERO_CELSIUS,
                carcass: Carcass::RIGID,
                camber: 0.0,
                radius: 0.0,
            };
            (0..5000)
                .map(|_| {
                    let out = brush.step(&mut state, &input, dt);
                    (state.slid(brush.elements)[mid], out.forces.fy / fz)
                })
                .collect()
        })
        .collect();
    let at = |run: &[(f64, f64)], s: f64| run.iter().find(|p| p.0 >= s).map_or(f64::NAN, |p| p.1);
    for i in 0..=60 {
        let s = 0.05e-3 * i as f64;
        let mut row = vec![s * 1e3];
        row.extend(runs.iter().map(|r| at(r, s)));
        rec.record(&row);
    }
    println!("history: the whole patch slid sideways at {PUSH} m/s from rest, mu_y against the distance slid (s_0 {:.2} mm):", law.flash_distance * 1e3);
    println!("  {:>8} {:>8} {:>8} {:>8} {:>8} {:>8} {:>8}", "T", "start", "0.1 mm", "0.2 mm", "0.4 mm", "1 mm", "2 mm");
    for (t, r) in temps.iter().zip(&runs) {
        let first = r.iter().find(|p| p.0 > 0.0).map_or(f64::NAN, |p| p.1);
        println!(
            "  {:>6.0} C {first:>8.3} {:>8.3} {:>8.3} {:>8.3} {:>8.3} {:>8.3}",
            t,
            at(r, 0.1e-3),
            at(r, 0.2e-3),
            at(r, 0.4e-3),
            at(r, 1e-3),
            at(r, 2e-3)
        );
    }
    rec
}
