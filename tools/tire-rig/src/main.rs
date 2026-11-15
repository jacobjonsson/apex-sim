//! Headless tire test rig, the software equivalent of a flat-track tire tester.
//!
//! Usage: tire-rig [TIRE_TOML] [WHEEL_TOML] [OUT_DIR]
//!        tire-rig fit-brush [TIRE_TOML] [PATCH_LENGTH_FACTOR]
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
//!   lockup_brush.csv, launch_brush.csv   the quarter-car runs on the brush
//!   slope_brush.csv         quarter car parked on a 20 % slope, then
//!                           pulling away
//! and the cost of a wheel step on each model.
//!
//! `fit-brush` prints a `[brush]` section fitted to the tire's MF at its
//! nominal load (`apex_tire::brush_fit`), default patch length factor 1.0.

use apex_core::clock::FixedStep;
use apex_core::telemetry::{Channel, Recorder};
use apex_tire::thermal::ZERO_CELSIUS;
use apex_tire::brush_fit;
use apex_tire::{Brush, MagicFormula, ThermalState, Tire, TireInput};
use apex_vehicle::quarter_car::QuarterCar;
use apex_vehicle::{TireModel, Wheel, WheelInput, WheelParams};
use std::sync::Arc;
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

fn main() -> ExitCode {
    let mut args = std::env::args().skip(1).peekable();
    let result = if args.peek().map(String::as_str) == Some("fit-brush") {
        args.next();
        let tire_path = PathBuf::from(args.next().unwrap_or_else(|| DEFAULT_TIRE.into()));
        let factor = args.next().map_or(Ok(1.0), |f| f.parse::<f64>().map_err(|e| format!("patch length factor {f:?}: {e}")));
        factor.map_err(Into::into).and_then(|c| fit_brush(&tire_path, c))
    } else {
        let tire_path = PathBuf::from(args.next().unwrap_or_else(|| DEFAULT_TIRE.into()));
        let wheel_path = PathBuf::from(args.next().unwrap_or_else(|| DEFAULT_WHEEL.into()));
        let out_dir = PathBuf::from(args.next().unwrap_or_else(|| DEFAULT_OUT.into()));
        run(&tire_path, &wheel_path, &out_dir)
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
    save(&lockup(new_car(TireModel::MagicFormula, 20.0)), out_dir, "lockup.csv")?;
    save(&launch(new_car(TireModel::MagicFormula, 0.0)), out_dir, "launch.csv")?;
    save(&thermal(new_wheel(TireModel::MagicFormula)), out_dir, "thermal.csv")?;

    if let Some(brush) = brush {
        println!("\nbrush model ({} cells, n {}, mu {} / {}):", brush.elements, brush.pressure_exponent, brush.friction_x, brush.friction_y);
        save(&brush_vs_mf(&full_tire, &brush, &loads), out_dir, "brush_vs_mf.csv")?;
        print!("brush ");
        save(&lockup(new_car(TireModel::Brush, 20.0)), out_dir, "lockup_brush.csv")?;
        print!("brush ");
        save(&launch(new_car(TireModel::Brush, 0.0)), out_dir, "launch_brush.csv")?;
        save(&slope(new_wheel(TireModel::Brush)), out_dir, "slope_brush.csv")?;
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
        let k = tire.structure.lateral_carcass_stiffness;
        let theory = match m {
            TireModel::MagicFormula => tire.relaxation_length_y(fz, 0.0),
            TireModel::Brush => {
                let b = tire.brush.expect("brush");
                let a = tire.brush_half_length(fz);
                2.0 * a / 3.0 + b.slip_stiffness_y(a) / k
            }
        };
        println!(
            "  {m:>5}: relaxation length {:.3} m (theory {theory:.3} m), 63 % after {:.1} ms ({:.3} m), steady Fy {steady:.0} N",
            delay,
            t63.unwrap_or(f64::NAN) * 1e3,
            t63.unwrap_or(f64::NAN) * SPEED
        );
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

    println!("  steady state vs MF, up to the MF peaks, error in % of the MF peak force (RMS / max), and past them:");
    println!("  {:>7} {:>13} {:>13} {:>13} {:>13} {:>10} {:>10}", "Fz N", "Fy to peak", "Fx to peak", "Fy at 12deg", "Fx at -100%", "a mm", "trail mm");
    for &fz in loads {
        let e = brush_fit::compare(tire, brush, fz);
        let at = |f_brush: f64, f_mf: f64| 100.0 * (f_brush / f_mf - 1.0);
        let a = tire.brush_half_length(fz);
        let alpha = 12f64.to_radians();
        let fy = at(brush.steady_state(fz, a, 0.0, alpha, 1.0).forces.fy, mf.pure_lateral(fz, alpha, 0.0));
        let fx = at(brush.steady_state(fz, a, -1.0, 0.0, 1.0).forces.fx, mf.pure_longitudinal(fz, -1.0, 0.0));
        println!(
            "  {fz:>7.0} {:>6.1} /{:>5.1} {:>6.1} /{:>5.1} {fy:>+12.1}% {fx:>+12.1}% {:>10.1} {:>4.1} / {:.1}",
            100.0 * e.rms_y,
            100.0 * e.max_y,
            100.0 * e.rms_x,
            100.0 * e.max_x,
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

/// Print a `[brush]` section fitted to the tire's MF at its nominal load.
fn fit_brush(tire_path: &Path, patch_length_factor: f64) -> Result<(), Box<dyn Error>> {
    let text = fs::read_to_string(tire_path).map_err(|e| format!("reading {}: {e}", tire_path.display()))?;
    let tire = Tire::from_toml_str(&text)?;
    let elements = tire.brush.map_or(30, |b| b.elements);
    let (b, e) = brush_fit::fit(&tire, patch_length_factor, elements);
    let fz = tire.mf.nominal_load;
    let a = patch_length_factor * tire.contact_half_length(fz);
    println!("# {} fitted at Fz0 {fz:.0} N: a {:.1} mm, RMS {:.1} %, max {:.1} % of the peak force up to the peaks", tire_path.display(), a * 1e3, e.rms() * 100.0, e.max() * 100.0);
    println!("# trail at zero slip {:.1} mm (MF {:.1} mm)", e.trail * 1e3, e.trail_mf * 1e3);
    println!("[brush]");
    println!("elements = {}", b.elements);
    println!("patch_length_factor = {}", b.patch_length_factor);
    println!("pressure_exponent = {:.2}", b.pressure_exponent);
    println!("stiffness_x = {:.4e}", b.stiffness_x);
    println!("stiffness_y = {:.4e}", b.stiffness_y);
    println!("friction_x = {:.3}", b.friction_x);
    println!("friction_y = {:.3}", b.friction_y);
    for f in LOAD_FACTORS {
        let e = brush_fit::compare(&tire, &b, f * fz);
        println!("# at {:.0} N: RMS {:.1} %, max {:.1} %", f * fz, e.rms() * 100.0, e.max() * 100.0);
    }
    Ok(())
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
