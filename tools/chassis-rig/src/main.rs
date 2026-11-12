//! Headless vehicle test scenarios, the standard handling tests run on a
//! proving ground.
//!
//! Usage: chassis-rig [CAR_TOML relative to data/] [OUT_DIR]
//!
//! Writes into OUT_DIR (default `out/chassis-rig`):
//!   step_steer.csv   25 m/s, 3 deg road-wheel step: yaw response
//!   ramp_steer.csv   20 m/s, slow steering ramp to the limit: understeer,
//!                    and whether steering torque peaks before grip does
//!   braking.csv      30 m/s, full brakes to a stop
//!   acceleration.csv standing start, full throttle, upshifts at 6500 rpm

use apex_core::clock::FixedStep;
use apex_core::telemetry::{Channel, Recorder};
use apex_vehicle::car::{FL, FR, RL, RR};
use apex_vehicle::{Car, CarDefinition, CarOutput, Controls, GRAVITY};
use std::error::Error;
use std::fs::{self, File};
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

const DEFAULT_CAR: &str = "cars/ff1600_placeholder.toml";
const DEFAULT_OUT: &str = "out/chassis-rig";
const PHYSICS_HZ: u32 = 1000;

fn main() -> ExitCode {
    let mut args = std::env::args().skip(1);
    let car_file = args.next().unwrap_or_else(|| DEFAULT_CAR.into());
    let out_dir = PathBuf::from(args.next().unwrap_or_else(|| DEFAULT_OUT.into()));
    match run(&car_file, &out_dir) {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("chassis-rig: {e}");
            ExitCode::FAILURE
        }
    }
}

fn run(car_file: &str, out_dir: &Path) -> Result<(), Box<dyn Error>> {
    let def = CarDefinition::load(Path::new("data"), car_file)?;
    fs::create_dir_all(out_dir)?;
    println!("car: {car_file}\n");

    save(&step_steer(Car::new(def.clone())), out_dir, "step_steer.csv")?;
    save(&ramp_steer(Car::new(def.clone())), out_dir, "ramp_steer.csv")?;
    save(&braking(Car::new(def.clone())), out_dir, "braking.csv")?;
    save(&acceleration(Car::new(def)), out_dir, "acceleration.csv")?;

    println!("\nwrote CSVs to {}", out_dir.display());
    Ok(())
}

fn save(rec: &Recorder, dir: &Path, name: &str) -> Result<(), Box<dyn Error>> {
    rec.write_csv(BufWriter::new(File::create(dir.join(name))?))?;
    Ok(())
}

fn channels() -> Vec<Channel> {
    let mut ch = vec![
        Channel::new("time", "s"),
        Channel::new("speed", "m/s"),
        Channel::new("steering_wheel", "deg"),
        Channel::new("yaw_rate", "deg/s"),
        Channel::new("lat_accel", "g"),
        Channel::new("long_accel", "g"),
        Channel::new("sideslip", "deg"),
        Channel::new("steering_torque", "N m"),
    ];
    for c in ["fl", "fr", "rl", "rr"] {
        ch.push(Channel::new(format!("fz_{c}"), "N"));
    }
    for c in ["fl", "fr", "rl", "rr"] {
        ch.push(Channel::new(format!("slip_angle_{c}"), "deg"));
    }
    ch
}

fn record(rec: &mut Recorder, t: f64, car: &Car, c: &Controls, out: &CarOutput) {
    let v = car.body_velocity();
    let mut row = vec![
        t,
        v.x,
        c.steering_wheel_angle.to_degrees(),
        car.angular_velocity.z.to_degrees(),
        out.acceleration.y / GRAVITY,
        out.acceleration.x / GRAVITY,
        v.y.atan2(v.x.abs().max(0.1)).to_degrees(), // sideslip beta
        out.steering_torque,
    ];
    row.extend([FL, FR, RL, RR].map(|i| out.corners[i].fz));
    row.extend([FL, FR, RL, RR].map(|i| out.corners[i].wheel.slip_angle.to_degrees()));
    rec.record(&row);
}

/// Simple speed-holding throttle/brake controller.
fn hold_speed(car: &Car, target: f64) -> (f64, f64) {
    let err = target - car.body_velocity().x;
    ((0.5 * err).clamp(0.0, 1.0), (-0.5 * err).clamp(0.0, 1.0))
}

fn col(rec: &Recorder, name: &str) -> Vec<f64> {
    rec.column(rec.channel_index(name).expect("channel exists")).collect()
}

fn step_steer(mut car: Car) -> Recorder {
    const SPEED: f64 = 25.0;
    const STEP_AT: f64 = 1.0;
    let road_deg: f64 = 3.0;
    let sw = road_deg.to_radians() * car.definition().params.steering.ratio;
    let dt = FixedStep::from_rate_hz(PHYSICS_HZ, 1).dt();
    car.set_speed(SPEED);
    let mut rec = Recorder::new(channels());
    for i in 0..(5.0 / dt) as usize {
        let t = i as f64 * dt;
        let (throttle, brake) = hold_speed(&car, SPEED);
        let c = Controls { steering_wheel_angle: if t >= STEP_AT { sw } else { 0.0 }, throttle, brake, clutch: None };
        let out = car.step(&c, dt);
        record(&mut rec, t, &car, &c, &out);
    }

    let t = col(&rec, "time");
    let r = col(&rec, "yaw_rate");
    let ay = col(&rec, "lat_accel");
    let steady = r[r.len() - 1];
    let peak = r.iter().copied().fold(f64::MIN, f64::max);
    let rise = t.iter().zip(&r).find(|(_, y)| **y >= 0.9 * steady).map_or(f64::NAN, |(t, _)| t - STEP_AT);
    let neutral = SPEED * road_deg.to_radians() / car.definition().params.geometry.wheelbase;
    println!(
        "step steer {road_deg} deg at {SPEED} m/s: yaw rate {steady:.1} deg/s (neutral-steer {:.1}), \
         90% after {:.0} ms, overshoot {:.0}%, ay {:.2} g",
        neutral.to_degrees(),
        rise * 1e3,
        (peak / steady - 1.0) * 100.0,
        ay[ay.len() - 1]
    );
    rec
}

fn ramp_steer(mut car: Car) -> Recorder {
    const SPEED: f64 = 20.0;
    const RATE_DEG_PER_S: f64 = 8.0; // steering wheel
    const DURATION: f64 = 20.0;
    let dt = FixedStep::from_rate_hz(PHYSICS_HZ, 1).dt();
    car.set_speed(SPEED);
    let mut rec = Recorder::new(channels());
    for i in 0..(DURATION / dt) as usize {
        let t = i as f64 * dt;
        let (throttle, brake) = hold_speed(&car, SPEED);
        let c = Controls { steering_wheel_angle: (RATE_DEG_PER_S * t).to_radians(), throttle, brake, clutch: None };
        let out = car.step(&c, dt);
        record(&mut rec, t, &car, &c, &out);
        if car.body_velocity().y.abs() > 5.0 {
            break; // spun
        }
    }

    let sw = col(&rec, "steering_wheel");
    let ay = col(&rec, "lat_accel");
    let tq = col(&rec, "steering_torque");
    let argmax = |v: &[f64]| v.iter().enumerate().fold(0, |b, (i, x)| if *x > v[b] { i } else { b });
    let argmin = |v: &[f64]| v.iter().enumerate().fold(0, |b, (i, x)| if *x < v[b] { i } else { b });
    let ay_peak = argmax(&ay);
    let tq_peak = argmin(&tq); // restoring torque is negative for a left turn

    // Understeer gradient from the linear range (0.1..0.4 g): steering-wheel
    // angle above the kinematic (neutral) angle per g, at the road wheels.
    let p = &car.definition().params;
    let kin = |a: f64| (p.geometry.wheelbase * a * GRAVITY / (SPEED * SPEED)).to_degrees();
    let pts: Vec<(f64, f64)> = sw
        .iter()
        .zip(&ay)
        .filter(|(_, a)| (0.1..0.4).contains(*a))
        .map(|(s, a)| (*a, s / p.steering.ratio - kin(*a)))
        .collect();
    let gradient = if pts.len() > 2 {
        let (a0, d0) = pts[0];
        let (a1, d1) = pts[pts.len() - 1];
        (d1 - d0) / (a1 - a0)
    } else {
        f64::NAN
    };

    println!(
        "ramp steer at {SPEED} m/s: understeer gradient {gradient:+.2} deg/g ({}), max ay {:.2} g at {:.0} deg wheel",
        if gradient >= 0.0 { "understeer" } else { "oversteer" },
        ay[ay_peak],
        sw[ay_peak]
    );
    println!(
        "  steering torque peaks at {:.1} N m at {:.0} deg wheel ({:.2} g): {}",
        -tq[tq_peak],
        sw[tq_peak],
        ay[tq_peak],
        if tq_peak < ay_peak { "lightens BEFORE the grip limit (as it should)" } else { "does NOT lighten before the limit" }
    );
    rec
}

fn braking(mut car: Car) -> Recorder {
    const SPEED: f64 = 30.0;
    let dt = FixedStep::from_rate_hz(PHYSICS_HZ, 1).dt();
    car.set_speed(SPEED);
    let mut rec = Recorder::new(channels());
    let mut distance = 0.0;
    let mut t = 0.0;
    let mut first_lock = None;
    while car.body_velocity().x > 0.05 && t < 10.0 {
        let c = Controls { brake: 1.0, ..Default::default() };
        let out = car.step(&c, dt);
        record(&mut rec, t, &car, &c, &out);
        if first_lock.is_none() {
            first_lock = [FL, FR, RL, RR].into_iter().find(|&i| car.wheel(i).omega() == 0.0).map(|i| (i, t));
        }
        distance += car.body_velocity().x * dt;
        t += dt;
    }
    let ax = col(&rec, "long_accel");
    let peak = ax.iter().copied().fold(f64::MAX, f64::min);
    let lock = first_lock.map_or("no wheel locked".to_string(), |(i, t)| {
        format!("{} locked first at {:.0} ms", ["FL", "FR", "RL", "RR"][i], t * 1e3)
    });
    println!("full braking from {SPEED} m/s: stopped in {distance:.1} m / {t:.2} s, peak {:.2} g, {lock}", -peak);
    rec
}

fn acceleration(mut car: Car) -> Recorder {
    const SHIFT_RPM: f64 = 6500.0;
    let dt = FixedStep::from_rate_hz(PHYSICS_HZ, 1).dt();
    let mut rec = Recorder::new(vec![
        Channel::new("time", "s"),
        Channel::new("speed", "km/h"),
        Channel::new("rpm", "rpm"),
        Channel::new("gear", "-"),
        Channel::new("long_accel", "g"),
        Channel::new("slip_ratio_rl", "-"),
    ]);
    let mut marks: Vec<String> = Vec::new();
    let mut next_mark = [50.0, 100.0, 160.0].into_iter().peekable();
    let mut last_gear = 1;
    let mut t = 0.0;
    while t < 40.0 {
        let out = car.step(&Controls { throttle: 1.0, ..Default::default() }, dt);
        if out.drivetrain.rpm > SHIFT_RPM {
            car.shift_up();
        }
        let kmh = car.body_velocity().x * 3.6;
        if out.drivetrain.gear > last_gear {
            marks.push(format!("{}->{} at {kmh:.0} km/h", last_gear, out.drivetrain.gear));
            last_gear = out.drivetrain.gear;
        }
        if let Some(&m) = next_mark.peek()
            && kmh >= m
        {
            marks.push(format!("0-{m:.0} km/h {t:.2} s"));
            next_mark.next();
        }
        rec.record(&[t, kmh, out.drivetrain.rpm, out.drivetrain.gear as f64, out.acceleration.x / GRAVITY, out.corners[RL].wheel.slip_ratio]);
        t += dt;
    }
    println!("acceleration: {}; top speed after 40 s {:.0} km/h", marks.join(", "), car.body_velocity().x * 3.6);
    rec
}