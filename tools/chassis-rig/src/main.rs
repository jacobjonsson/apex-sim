//! Headless vehicle test scenarios, the standard handling tests run on a
//! proving ground.
//!
//! Usage: chassis-rig [CAR_TOML relative to data/] [OUT_DIR]
//!
//! Prints the suspension kinematics (roll centres, camber curves, anti
//! geometry, wheel-hop frequencies), then checks the running car against
//! them: lateral load transfer and its geometric/elastic split, camber,
//! and the anti effects in braking and acceleration.
//!
//! Writes into OUT_DIR (default `out/chassis-rig`):
//!   skidpad.csv      20 m/s, constant 2 deg road-wheel steer, steady state
//!   step_steer.csv   25 m/s, 3 deg road-wheel step: yaw response
//!   ramp_steer.csv   20 m/s, slow steering ramp to the limit: understeer,
//!                    and whether steering torque peaks before grip does
//!   braking.csv      30 m/s, full brakes to a stop
//!   acceleration.csv standing start, full throttle, upshifts at 6500 rpm
//!   shunt.csv        tip-in in 2nd: part throttle -> 1 at 17 m/s, driveline
//!                    torque ringing (shunt) and how fast the tires damp it
//!
//! Ends with the validation table (`apex_vehicle::validation`): each target,
//! its band and basis (reg = class rules, pub = published, est = our
//! estimate), the measured value and PASS/FAIL. Exits non-zero on a FAIL.

use apex_core::clock::FixedStep;
use apex_core::math::Vec3;
use apex_core::telemetry::{Channel, Recorder};
use apex_vehicle::car::{FL, FR, RL, RR};
use apex_vehicle::validation::{self, FF1600_TARGETS};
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

    kinematics(&def);
    save(&skidpad(Car::new(def.clone())), out_dir, "skidpad.csv")?;
    anti_pitch(&def);
    save(&step_steer(Car::new(def.clone())), out_dir, "step_steer.csv")?;
    save(&ramp_steer(Car::new(def.clone())), out_dir, "ramp_steer.csv")?;
    save(&braking(Car::new(def.clone())), out_dir, "braking.csv")?;
    save(&acceleration(Car::new(def.clone())), out_dir, "acceleration.csv")?;
    save(&driveline(&def), out_dir, "shunt.csv")?;

    println!("\nwrote CSVs to {}", out_dir.display());
    validate(&def)
}

/// Prints the validation table; an error if any target fails.
fn validate(def: &CarDefinition) -> Result<(), Box<dyn Error>> {
    let m = validation::measure(def);
    println!("\nvalidation (FF1600 targets; sources in docs/VALIDATION.md):");
    let mut failed = 0;
    for (t, v, ok) in validation::check(FF1600_TARGETS, &m) {
        failed += usize::from(!ok);
        println!(
            "  {:<42} {v:>8.2} {:<6} [{:>6.2}, {:>6.2}] {}  {}",
            t.name,
            t.unit,
            t.min,
            t.max,
            t.basis.label(),
            if ok { "PASS" } else { "FAIL" }
        );
    }
    let (r, s) = (&m.ramp, &m.step);
    println!(
        "  peak power at {:.0} rpm; steering torque {:.1} N m at 0.5 g, {:.1} N m at 1.0 g, peak {:.1} N m at {:.2} g (grip {:.2} g); step steer {:.1} N m",
        m.peak_power_rpm, r.torque_at_half_g, r.torque_at_1g, r.torque_peak, r.torque_peak_ay, r.max_ay, s.torque
    );
    println!(
        "  braking 100-0: {:.2} s; step steer yaw rate {:.1} deg/s (neutral {:.1})",
        m.braking.time, s.yaw_rate, s.neutral_yaw_rate
    );
    if failed > 0 {
        return Err(format!("{failed} validation target(s) failed").into());
    }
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
    for c in ["fl", "fr", "rl", "rr"] {
        ch.push(Channel::new(format!("travel_{c}"), "mm"));
    }
    for c in ["fl", "fr", "rl", "rr"] {
        ch.push(Channel::new(format!("camber_{c}"), "deg"));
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
    row.extend([FL, FR, RL, RR].map(|i| out.corners[i].travel * 1e3));
    row.extend([FL, FR, RL, RR].map(|i| out.corners[i].camber.to_degrees()));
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
/// The car at rest after settling: the reference loads and spring forces.
fn settled(def: &CarDefinition) -> CarOutput {
    let mut car = Car::new(def.clone());
    let mut out = CarOutput::default();
    for _ in 0..2000 {
        out = car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
    }
    out
}

/// Front-view and side-view geometry per axle, from the car file.
fn kinematics(def: &CarDefinition) {
    let p = &def.params;
    let (h, l, bias) = (p.mass.cg_height, p.geometry.wheelbase, p.brakes.front_bias);
    let rest = settled(def);
    println!("suspension kinematics (linearised about ride height):");
    for (front, axle, track, tire) in [
        (true, &p.front, p.geometry.track_front, &def.front_tire),
        (false, &p.rear, p.geometry.track_rear, &def.rear_tire),
    ] {
        let g = axle.geometry(track);
        let hop = ((axle.wheel_rate + tire.structure.vertical_stiffness) / axle.unsprung_mass).sqrt() / std::f64::consts::TAU;
        let anti = if front {
            format!("anti-dive {:.0}%", 100.0 * g.anti_brake(bias, h, l))
        } else {
            let radius = tire.loaded_radius(rest.corners[RL].fz);
            format!(
                "anti-lift {:.0}%, anti-squat {:.0}%",
                100.0 * g.anti_brake(1.0 - bias, h, l),
                100.0 * g.anti_squat(radius, h, l)
            )
        };
        println!(
            "  {} roll centre {:.0} mm, camber gain {:+.2} deg/10 mm, bump steer {:+.2} deg/10 mm, {anti}; wheel hop {hop:.1} Hz",
            if front { "front" } else { "rear " },
            g.roll_centre_height * 1e3,
            g.camber_gain().to_degrees() * 0.01,
            axle.bump_steer_deg_per_m * 0.01,
        );
        // Camber relative to the body (negative = top of the wheel inboard).
        let curve: Vec<String> = [-40.0_f64, -20.0, 0.0, 20.0, 40.0]
            .iter()
            .map(|mm| format!("{mm:+.0} mm {:+.2}", axle.static_camber_deg + (g.camber_gain() * mm * 1e-3).to_degrees()))
            .collect();
        println!("        camber curve (deg): {}", curve.join(", "));
    }
    println!();
}

fn skidpad(mut car: Car) -> Recorder {
    const SPEED: f64 = 20.0;
    let p = car.definition().params.clone();
    let sw = 2.0_f64.to_radians() * p.steering.ratio;
    let dt = FixedStep::from_rate_hz(PHYSICS_HZ, 1).dt();
    let rest = settled(car.definition());
    car.set_speed(SPEED);
    let mut rec = Recorder::new(channels());
    let mut out = CarOutput::default();
    for i in 0..(8.0 / dt) as usize {
        let (throttle, brake) = hold_speed(&car, SPEED);
        let c = Controls { steering_wheel_angle: sw, throttle, brake, clutch: None };
        out = car.step(&c, dt);
        record(&mut rec, i as f64 * dt, &car, &c, &out);
    }

    let ay = out.acceleration.y;
    let c = &out.corners;
    let track = 0.5 * (p.geometry.track_front + p.geometry.track_rear);
    let transfer = (c[FR].fz + c[RR].fz) - (c[FL].fz + c[RL].fz);
    let expected = 2.0 * p.mass.mass * ay * p.mass.cg_height / track;
    let roll = car.orientation.rotate(Vec3::Y).z.asin();
    println!(
        "skidpad 2 deg at {SPEED} m/s: ay {:.2} g, roll {:.2} deg/g; lateral load transfer {transfer:.0} N vs 2 m ay h / t {expected:.0} N ({:+.1}%)",
        ay / GRAVITY,
        roll.to_degrees() / (ay / GRAVITY),
        (transfer / expected - 1.0) * 100.0
    );
    for (name, axle, l, r, t) in [
        ("front", &p.front, FL, FR, p.geometry.track_front),
        ("rear ", &p.rear, RL, RR, p.geometry.track_rear),
    ] {
        let total = c[r].fz - c[l].fz;
        let elastic = c[r].suspension_force - c[l].suspension_force;
        // Lateral force reaching the body: tire force less what accelerates
        // the unsprung masses.
        let fy = c[l].wheel.forces.fy + c[r].wheel.forces.fy - 2.0 * axle.unsprung_mass * ay;
        println!(
            "  {name} transfer {:.0} N per wheel, {:.0}% through the links: roll centre {:.0} mm measured vs {:.0} mm (body roll moves it)",
            0.5 * total,
            100.0 * (1.0 - elastic / total),
            (total - elastic) * 0.5 * t / fy * 1e3,
            axle.roll_centre_height * 1e3
        );
    }
    // Outer front camber relative to the ground: static + gain x travel +
    // the camber from steering about the tilted kingpin, less body roll
    // (ISO: positive leans the top to the left).
    let g = p.front.geometry(p.geometry.track_front);
    let static_camber = -p.front.static_camber_deg.to_radians();
    let steer_camber = car.kingpin(FR).map_or(0.0, |k| k.steer(k.solve(c[FR].steer_angle).0).camber - static_camber);
    let predicted = static_camber - g.camber_gain() * c[FR].travel + steer_camber - roll;
    println!(
        "  outer front: {:+.1} mm travel, camber {:+.2} deg ISO vs {:+.2} predicted (static {:+.2}, steering {:+.2})",
        c[FR].travel * 1e3,
        c[FR].camber.to_degrees(),
        predicted.to_degrees(),
        rest.corners[FR].camber.to_degrees(),
        steer_camber.to_degrees()
    );
    rec
}

/// Share of each axle's longitudinal load transfer carried by the links
/// (1 - spring force change / load change), against the geometry.
fn anti_pitch(def: &CarDefinition) {
    let p = &def.params;
    let rest = settled(def);
    let share = |out: &CarOutput, l: usize, r: usize| {
        let dfz = out.corners[l].fz + out.corners[r].fz - rest.corners[l].fz - rest.corners[r].fz;
        let ds = out.corners[l].suspension_force + out.corners[r].suspension_force
            - rest.corners[l].suspension_force
            - rest.corners[r].suspension_force;
        1.0 - ds / dfz
    };
    let (h, l, bias) = (p.mass.cg_height, p.geometry.wheelbase, p.brakes.front_bias);
    let front = p.front.geometry(p.geometry.track_front);
    let rear = p.rear.geometry(p.geometry.track_rear);

    // Braking, clutch in: engine braking would act through the half-shafts.
    let mut car = Car::new(def.clone());
    car.set_speed(25.0);
    let mut out = CarOutput::default();
    for _ in 0..1000 {
        out = car.step(&Controls { brake: 0.5, clutch: Some(1.0), ..Default::default() }, 1e-3);
    }
    println!(
        "braking {:.2} g: anti-dive {:.0}% (geometry {:.0}%), anti-lift {:.0}% (geometry {:.0}%); travel front {:+.1} mm, rear {:+.1} mm",
        -out.acceleration.x / GRAVITY,
        100.0 * share(&out, FL, FR),
        100.0 * front.anti_brake(bias, h, l),
        100.0 * share(&out, RL, RR),
        100.0 * rear.anti_brake(1.0 - bias, h, l),
        out.corners[FL].travel * 1e3,
        out.corners[RL].travel * 1e3
    );

    let mut car = Car::new(def.clone());
    for _ in 0..1500 {
        out = car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
    }
    let radius = def.rear_tire.loaded_radius(rest.corners[RL].fz);
    println!(
        "accelerating {:.2} g: anti-squat {:.0}% (geometry {:.0}%); travel rear {:+.1} mm",
        out.acceleration.x / GRAVITY,
        100.0 * share(&out, RL, RR),
        100.0 * rear.anti_squat(radius, h, l),
        out.corners[RL].travel * 1e3
    );
    println!("  (geometry: the textbook figure, which leaves out the unsprung masses' own inertia)\n");
}

/// Tip-in from steady part throttle in `gear` at `speed`: the shaft torque
/// rings at the shunt frequency. Returns the shaft-torque trace after the
/// step and the dt.
fn tip_in(def: &CarDefinition, gear: i32, speed: f64) -> (Vec<f64>, Vec<f64>, f64) {
    let dt = FixedStep::from_rate_hz(PHYSICS_HZ, 1).dt();
    let mut car = Car::new(def.clone());
    car.set_speed(speed);
    assert_eq!(car.drivetrain().gear(), gear, "set_speed picks the gear for this speed");
    car.set_lever(Some(gear));
    let mut shaft = Vec::new();
    let mut accel = Vec::new();
    let mut t = 0.0;
    while t < 4.0 {
        // Hold the speed at part throttle, then floor it.
        let throttle = if t < 3.0 { hold_speed(&car, speed).0.min(0.3) } else { 1.0 };
        let out = car.step(&Controls { throttle, clutch: Some(0.0), ..Default::default() }, dt);
        if t >= 3.0 - 0.1 {
            shaft.push(out.drivetrain.shaft_torque);
            accel.push(out.acceleration.x / GRAVITY);
        }
        t += dt;
    }
    (shaft, accel, dt)
}

/// Ringing after a step: frequency from the first two peaks [Hz], overshoot
/// of the first peak over the value 0.4-0.6 s after the step, and the time
/// to settle within 5 % of that value [s].
fn ringing(trace: &[f64], dt: f64) -> (f64, f64, f64) {
    let window = &trace[(0.4 / dt) as usize..(0.6 / dt) as usize];
    let settled = window.iter().sum::<f64>() / window.len() as f64;
    let peaks: Vec<usize> = (1..(0.6 / dt) as usize).filter(|&i| trace[i] > trace[i - 1] && trace[i] >= trace[i + 1]).collect();
    let freq = if peaks.len() >= 2 { 1.0 / ((peaks[1] - peaks[0]) as f64 * dt) } else { f64::NAN };
    let overshoot = peaks.first().map_or(0.0, |&i| trace[i] / settled - 1.0);
    let last_out = (0..(0.6 / dt) as usize).rev().find(|&i| (trace[i] - settled).abs() > 0.05 * settled.abs()).unwrap_or(0);
    (freq, overshoot, last_out as f64 * dt)
}

fn driveline(def: &CarDefinition) -> Recorder {
    let dt = FixedStep::from_rate_hz(PHYSICS_HZ, 1).dt();
    let p = def.params.drivetrain();
    let d = &p.driveline;
    println!("
driveline: k {:.0} N m/rad, efficiency {:.0}%{}", d.stiffness, d.efficiency * 100.0, if p.lsd.is_some() { ", LSD" } else { ", open diff" });
    let mut rec = Recorder::new(vec![
        Channel::new("time", "s"),
        Channel::new("shaft_torque", "N m"),
        Channel::new("long_accel", "g"),
    ]);
    for (gear, speed) in [(2, 17.0), (3, 24.0)] {
        let (shaft, accel, h) = tip_in(def, gear, speed);
        let skip = (0.1 / h) as usize;
        let (f, overshoot, settle) = ringing(&shaft[skip..], h);
        let (_, accel_overshoot, _) = ringing(&accel[skip..], h);
        let g = p.overall_ratio(gear);
        let held = (d.stiffness / (p.engine.inertia * g * g + d.inertia)).sqrt() / std::f64::consts::TAU;
        println!(
            "  tip-in in {gear} at {:.0} km/h: shunt {f:.1} Hz (rigid-wheel model {held:.1} Hz), shaft torque overshoot {:.0}%, accel overshoot {:.0}%, settles (5%) in {:.2} s",
            speed * 3.6,
            overshoot * 100.0,
            accel_overshoot * 100.0,
            settle,
        );
        if gear == 2 {
            for (i, (s, a)) in shaft.iter().zip(&accel).enumerate() {
                rec.record(&[i as f64 * h - 0.1, *s, *a]);
            }
        }
    }

    // Standing start on the clutch pedal (H-pattern): hold 4000 rpm, drop
    // the pedal through the bite over 0.3 s, full throttle, no upshift.
    let mut car = Car::new(def.clone());
    car.set_lever(Some(1));
    let (mut t, mut peak_kappa, mut min_rpm, mut t50): (f64, f64, f64, Option<f64>) = (0.0, 0.0, f64::MAX, None);
    let mut released: Option<f64> = None;
    while t < 6.0 && t50.is_none() {
        let rpm = car.drivetrain().rpm();
        let (throttle, pedal) = match released {
            None => ((0.002 * (4000.0 - rpm)).clamp(0.0, 1.0), 1.0),
            Some(t0) => (1.0, (1.0 - (t - t0) / 0.3).max(0.0)),
        };
        if released.is_none() && t > 1.0 {
            released = Some(t);
        }
        let out = car.step(&Controls { throttle, clutch: Some(pedal), ..Default::default() }, dt);
        if released.is_some() {
            peak_kappa = peak_kappa.max(out.corners[RL].wheel.slip_ratio);
            min_rpm = min_rpm.min(out.drivetrain.rpm);
        }
        if car.body_velocity().x >= 50.0 / 3.6 {
            t50 = released.map(|t0| t - t0);
        }
        t += dt;
    }
    println!(
        "  clutch-pedal start at 4000 rpm: 0-50 km/h {}, rpm dips to {min_rpm:.0}, peak rear slip ratio {peak_kappa:.2}",
        t50.map_or("not reached".into(), |t| format!("{t:.2} s")),
    );

    // Clutch dump at 6500 rpm: deep wheelspin, the force follows the true slip.
    let mut car = Car::new(def.clone());
    car.set_lever(Some(1));
    let mut t = 0.0;
    let mut peak_kappa: f64 = 0.0;
    let mut kmh_1s = 0.0;
    while t < 2.0 {
        let rpm = car.drivetrain().rpm();
        let dumped = t >= 1.0;
        let throttle = if dumped { 1.0 } else { (0.002 * (6500.0 - rpm)).clamp(0.0, 1.0) };
        let out = car.step(&Controls { throttle, clutch: Some(if dumped { 0.0 } else { 1.0 }), ..Default::default() }, dt);
        if dumped {
            peak_kappa = peak_kappa.max(out.corners[RL].wheel.slip_ratio);
        }
        t += dt;
        if (t - 2.0).abs() < dt / 2.0 {
            kmh_1s = car.body_velocity().x * 3.6;
        }
    }
    println!("  clutch dump at 6500 rpm: peak rear slip ratio {peak_kappa:.1}, {kmh_1s:.0} km/h after 1 s");

    // Reverse: from rest, sequential down twice (1 -> N -> R), part throttle.
    let mut car = Car::new(def.clone());
    let mut t = 0.0;
    while t < 4.0 {
        if t < 0.5 {
            car.shift_down();
        }
        car.step(&Controls { throttle: if t > 0.5 { 0.3 } else { 0.0 }, ..Default::default() }, dt);
        t += dt;
    }
    println!("  reverse (gear {}): {:.1} km/h after 3.5 s at 30% throttle", car.drivetrain().gear(), car.body_velocity().x * 3.6);

    // Losses at speed.
    let mut car = Car::new(def.clone());
    car.set_speed(50.0);
    let mut out = CarOutput::default();
    for _ in 0..3000 {
        let (throttle, brake) = hold_speed(&car, 50.0);
        out = car.step(&Controls { throttle, brake, ..Default::default() }, dt);
    }
    let engine_power = out.drivetrain.clutch_torque * out.drivetrain.rpm * std::f64::consts::TAU / 60.0;
    println!(
        "  cruising at 180 km/h: gearbox loses {:.1} kW of {:.1} kW ({:.1}%)",
        out.drivetrain.loss_power / 1e3,
        engine_power / 1e3,
        100.0 * out.drivetrain.loss_power / engine_power
    );
    rec
}
