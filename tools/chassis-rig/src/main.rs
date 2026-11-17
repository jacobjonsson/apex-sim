//! Headless vehicle test scenarios, the standard handling tests run on a
//! proving ground.
//!
//! Usage: chassis-rig [CAR_TOML relative to data/] [OUT_DIR] [--layout rwd|fwd|awd]
//!
//! `--layout` drives the car file's car through other wheels, built in code
//! (APE-209, `validation::layout_variant`): `fwd` the fronts (its `[lsd]`
//! on the front axle), `awd` all four through a clutch-pack centre
//! differential, 40 % to the front (preload 50 N m, ramps 0.3 on power /
//! 0.1 on the overrun), open axle differentials but the car's `[lsd]` at
//! the rear, the front final drive matched to the tire sizes
//! (`CarDefinition::matched_front_ratio`); the driven front on a
//! transverse engine's unequal half-shafts (0.40 / 0.70 m) through CV
//! joints (APE-218). Its CSVs go to `out/chassis-rig-fwd` (or `-awd`)
//! unless OUT_DIR is given; the FF1600's variants have validation tables
//! of their own (estimates, `validation::FWD_TARGETS`, `AWD_TARGETS`).
//! A car file with targets of its own (`validation::car_targets`: the
//! FF1600's) ends with its validation table and
//! exits non-zero on a FAIL.
//!
//! Torque steer (APE-218), for a car driving its fronts through CV joints:
//! the joints' angles at ride height and the steering-wheel torque holding
//! the wheel straight at full throttle 0-100 km/h, on the car's
//! half-shafts and on equal ones of their mean length.
//!
//! Prints the suspension kinematics (roll centres, camber gain, anti
//! geometry, wheel-hop frequencies; a 3D linkage's hardpoints and each
//! pivot axis' plan-view sweep; then per
//! axle camber, roll centre, bump steer, anti-dive/-lift/-squat and the
//! side-view IC, steering axis and bump-stop force against travel, and the
//! roll centre in roll; the compliance steer and camber against lateral
//! and braking force (APE-237); then each bump rubber's hysteresis loop, the
//! energy one squash loses at 1 kHz and 360 Hz (with rate-dependent
//! damping, also a squash four times faster); then the steering gear: a
//! car steered through its rack (APE-223) gets each front wheel's angle,
//! gear and the Ackermann % against steering-wheel angle, the bump
//! steer at the lock, and with `[steering.stiffness]` (APE-252) the
//! stiffness at the rim and the toe per kingpin moment), then checks the running
//! car against
//! them: lateral load transfer and its geometric/elastic split, camber
//! (and the outside wheels' compliance toe and camber on the skidpad, and
//! how far the steering yields there: the rack's shift, the road-wheel
//! angle it takes off and the gear from rim to wheel against the rigid
//! steering's),
//! and the anti effects in braking and acceleration; and bump rubbers and
//! droop limits in use (full braking, a kerb strip rolling and braking,
//! each against the linear suspension); then the aero map: downforce and
//! balance against heave, pitch, yaw and roll, and as the running car
//! measures them.
//!
//! Writes into OUT_DIR (default `out/chassis-rig`):
//!   skidpad.csv      20 m/s, constant 2 deg road-wheel steer, steady state
//!   step_steer.csv   25 m/s, 3 deg road-wheel step: yaw response
//!   ramp_steer.csv   20 m/s, slow steering ramp to the limit: understeer,
//!                    and whether steering torque peaks before grip does
//!   braking.csv      30 m/s, full brakes to a stop
//!   acceleration.csv standing start, full throttle, upshifts 300 rpm short
//!                    of the limiter (6500 rpm in the FF1600)
//!   shunt.csv        tip-in in 2nd: part throttle -> 1 at 17 m/s (another
//!                    car's gearing: 4000 rpm in 2nd), driveline
//!                    torque ringing (shunt) and how fast the tires damp it,
//!                    the engine on its mean torque (firing pulses off),
//!                    against the rigid-wheel model on the driven axles'
//!                    springs (all-wheel drive: both, `shunt_stiffness`)
//!   brake_fade.csv   repeated hard stops (below), every 10 ms: front-left
//!                    and rear-left disc and pad temperatures, friction,
//!                    brake power and heat into the hub
//!
//! Tire temperatures: the ramp steer and full braking from 100 km/h with
//! warm tires (as `Car::new`, what the validation uses) and with tires at
//! 20 and 5 degC (a first lap), and a sustained skidpad that warms them up.
//!
//! Brakes (APE-188): line pressures and torques at full pedal, each pad's
//! window and cold bite; then 20 hard stops (`validation::FadeTest`) from
//! 80 % of the top speed, the pedal held at 1 g of brake torque, 5 s at
//! speed between, from 20 degC: per stop the front disc's temperature as
//! it began and at its hottest, the pad, the rear disc, the lowest
//! friction, the distance and the mean deceleration; and the first stop
//! again with warm brakes. A car with constant-friction brakes says so.
//!
//! Driveline (APE-75), after the shunt, launches, shifts and the stall
//! restart: sequential shifts as the robot makes them (APE-230: through
//! the barrel, flat, when the car has one), each upshift at full throttle
//! and each downshift on the overrun with its dogs' energy, the time until
//! the gear is in and the clutch locked, and the peak shaft torque;
//! H-pattern downshifts with the clutch floored, the energy each
//! dog engagement takes against `gearbox.dog_bounce_energy` and whether it
//! goes in or bounces out, and a clutchless one blipped to the revs;
//! cranking with the tank dry (how far the speed swings with the
//! compressions) and then with fuel (when it catches, when it idles); the
//! firing pulses (APE-230, on by default since APE-245; switched on for the test
//! either way): the idle's speed swing and the ECU's mean, at full throttle the
//! gas torque about the mean, the peak cylinder pressure (at 4500 rpm and
//! peak torque) and the shaft torque's ripple by gear and speed; the
//! driven axles on unequal half-shafts, built in code (0.40 / 0.70 m):
//! the shunt (firing pulses off), each wheel's torque and twist after a
//! tip-in, open and with a limited-slip differential.
//!
//! Understeer gradient off and on power: the ramp steer again with the
//! speed held by a PI throttle, freely and against a pull of 0.25 g at the
//! CG (a 25 % grade's worth: the driven wheels carry 0.25 g of drive at a
//! steady speed, with an acceleration's load transfer). All-wheel drive
//! also prints how the centre differential splits the torque.
//!
//! Driver aids (APE-264), for a car with `[brakes.abs]`,
//! `[traction_control]` or `[stability_control]`: a full-pedal stop from
//! 100 km/h with and without them (the ABS's cycles a second on the
//! front-left wheel, its pressure range and the fronts' mean slip, and at
//! 360 Hz), 0-100 km/h at full throttle with and without, a full stop on a
//! split-friction road (1.0 left, 0.3 right) with the wheel held straight
//! and with a driver steering against the yaw, and FMVSS 126's sine with
//! dwell at 5 to 13 times the angle for 0.3 g, with and without ESC.
//!
//! The fuel tank (APE-220): the fuel's and the car's CG as the tank
//! empties, the sloshing frequencies, the steady g at which the pickup
//! sucks air at each level, and a steady circle on a low tank.
//!
//! Ends with the validation table (`apex_vehicle::validation`): each target,
//! its band and basis (reg = class rules, pub = published, est = our
//! estimate), the measured value and PASS/FAIL. Exits non-zero on a FAIL.
//! The targets are the FF1600's: another car skips the table.
//!
//! `--summary FILE` (APE-372) also writes the key numbers by name as JSON
//! (`apex_core::rig_summary`): the validation table with its bands, the
//! kinematics, skidpad, braking, acceleration, kerb strips, driveline and
//! brake fade; `cargo xtask envelope` reads it.
//!
//! First it prints where the car's numbers come from (its provenance file,
//! APE-370: parameters per kind, the regulation, published and inferred
//! ones with their sources); `chassis-rig provenance [CAR]` prints only that.

use apex_core::clock::FixedStep;
use apex_core::math::Vec3;
use apex_core::rig_summary::{RigSummary, RigTarget};
use apex_core::telemetry::{Channel, Recorder};
use apex_tire::Ambient;
use apex_tire::thermal::ZERO_CELSIUS;
use apex_vehicle::aero::AeroAttitude;
use apex_vehicle::car::{FL, FR, RL, RR};
use apex_vehicle::drivetrain::{LsdParams, NEUTRAL};
use apex_vehicle::fuel::TankParams;
use apex_vehicle::validation;
use apex_vehicle::{Car, CarDefinition, CarOutput, CarParams, Controls, CornerOutput, DriveLayout, Drivetrain, GRAVITY, PerShaft};

/// The heat-soak run's step [s].
const RIG_DT: f64 = 1e-3;
use std::error::Error;
use std::fs::{self, File};
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Mutex;

const DEFAULT_CAR: &str = "cars/ff1600_placeholder.toml";
const DEFAULT_OUT: &str = "out/chassis-rig";
const PHYSICS_HZ: u32 = 1000;

fn main() -> ExitCode {
    let mut positional = Vec::new();
    let mut layout = None;
    let mut summary = None;
    let mut args = std::env::args().skip(1);
    while let Some(a) = args.next() {
        if a == "--summary" {
            let Some(path) = args.next() else {
                eprintln!("chassis-rig: --summary needs a file");
                return ExitCode::FAILURE;
            };
            summary = Some(PathBuf::from(path));
        } else if a == "--layout" {
            layout = match args.next().as_deref() {
                Some("rwd" | "rear") => Some(DriveLayout::Rear),
                Some("fwd" | "front") => Some(DriveLayout::Front),
                Some("awd" | "all") => Some(DriveLayout::All),
                other => {
                    eprintln!("chassis-rig: --layout takes rwd, fwd or awd, not {other:?}");
                    return ExitCode::FAILURE;
                }
            };
        } else {
            positional.push(a);
        }
    }
    // `chassis-rig provenance [CAR]`: only where the car's numbers come
    // from (APE-370), then exit.
    if positional.first().map(String::as_str) == Some("provenance") {
        let car_file = positional.get(1).cloned().unwrap_or_else(|| DEFAULT_CAR.into());
        return match provenance(&car_file) {
            Ok(true) => ExitCode::SUCCESS,
            Ok(false) => ExitCode::FAILURE,
            Err(e) => {
                eprintln!("chassis-rig: {e}");
                ExitCode::FAILURE
            }
        };
    }
    let mut positional = positional.into_iter();
    let car_file = positional.next().unwrap_or_else(|| DEFAULT_CAR.into());
    let default_out = match layout {
        Some(l @ (DriveLayout::Front | DriveLayout::All)) => format!("{DEFAULT_OUT}-{}", if l == DriveLayout::Front { "fwd" } else { "awd" }),
        _ => DEFAULT_OUT.into(),
    };
    let out_dir = PathBuf::from(positional.next().unwrap_or(default_out));
    let result = run(&car_file, layout, &out_dir);
    if let Some(path) = summary {
        let failure = result.as_ref().err().map(ToString::to_string);
        let s = SUMMARY.lock().map(|s| s.clone()).unwrap_or_default();
        let layout = layout.map_or("null".to_string(), |l| apex_core::rig_summary::quote(layout_name(l)));
        match s.write(&path, "chassis-rig", Some(&car_file), failure.as_deref(), &[("layout", layout)]) {
            Ok(()) => println!("summary: {}", path.display()),
            Err(e) => eprintln!("chassis-rig: writing {}: {e}", path.display()),
        }
    }
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("chassis-rig: {e}");
            ExitCode::FAILURE
        }
    }
}

/// The numbers `--summary` writes, gathered as each section prints them
/// (APE-372).
static SUMMARY: Mutex<RigSummary> = Mutex::new(RigSummary { metrics: Vec::new() });

/// One of `--summary`'s numbers: `group.name`.
fn metric(name: impl Into<String>, unit: &str, value: f64) {
    if let Ok(mut s) = SUMMARY.lock() {
        s.add(name, unit, value);
    }
}

/// `ZeroTo100` -> `zero_to_100`.
fn snake(name: &str) -> String {
    let mut out = String::new();
    let mut prev_lower = false;
    for c in name.chars() {
        if c.is_ascii_uppercase() {
            if !out.is_empty() {
                out.push('_');
            }
            out.push(c.to_ascii_lowercase());
            prev_lower = false;
        } else if c.is_ascii_digit() {
            if prev_lower {
                out.push('_');
            }
            out.push(c);
            prev_lower = false;
        } else {
            out.push(c);
            prev_lower = true;
        }
    }
    out
}

fn run(car_file: &str, layout: Option<DriveLayout>, out_dir: &Path) -> Result<(), Box<dyn Error>> {
    let mut def = CarDefinition::load(Path::new("data"), car_file)?;
    let variant = layout.is_some_and(|l| l != def.params.layout());
    if let Some(l) = layout {
        def = validation::layout_variant(&def, l);
    }
    fs::create_dir_all(out_dir)?;
    if variant {
        println!("car: {car_file}, driving {} (--layout, built in code)\n", layout_name(def.params.layout()));
    } else {
        println!("car: {car_file}\n");
        provenance(car_file)?;
        println!();
    }

    kinematics(&def);
    save(&skidpad(Car::new(def.clone())), out_dir, "skidpad.csv")?;
    anti_pitch(&def);
    travel_limits(&def);
    aero(&def);
    save(&step_steer(Car::new(def.clone())), out_dir, "step_steer.csv")?;
    save(&ramp_steer(Car::new(def.clone())), out_dir, "ramp_steer.csv")?;
    save(&braking(Car::new(def.clone())), out_dir, "braking.csv")?;
    save(&acceleration(Car::new(def.clone())), out_dir, "acceleration.csv")?;
    save(&driveline(&def), out_dir, "shunt.csv")?;
    power_understeer(&def);
    torque_steer(&def);
    power_steering(&def);
    driver_aids(&def);
    centre_split(&def);
    tire_temperatures(&def);
    brake_fade(&def, out_dir)?;
    fuel_tank(&def, RIG_DT);

    println!("\nwrote CSVs to {}", out_dir.display());
    let targets = match (variant, validation::car_targets(car_file)) {
        (false, Some(t)) => t,
        (true, _) if car_file == DEFAULT_CAR => validation::targets(def.params.layout()),
        _ => {
            let other = if variant { " driven through other wheels" } else { "" };
            println!("\nvalidation: targets exist for {DEFAULT_CAR} (and its --layout variants); none for {car_file}{other}");
            return Ok(());
        }
    };
    validate(&def, car_file, targets, variant)
}

/// Prints the car's provenance summary (APE-370): its parameters per kind
/// and the sourced ones. Ok(false) when the provenance file has problems
/// (`cargo test` fails on them too); a car without one says so.
fn provenance(car_file: &str) -> Result<bool, Box<dyn Error>> {
    use apex_vehicle::provenance::{self, Provenance};
    let data = Path::new("data");
    let file = provenance::path_for(car_file);
    let Some(p) = Provenance::for_car(data, car_file) else {
        println!("provenance: no {file} (every number unsourced)");
        return Ok(true);
    };
    let audit = provenance::audit(data, p?)?;
    println!("{}", audit.summary(&file));
    for (kind, n) in audit.counts() {
        metric(format!("provenance.{}", kind.label()), "count", n as f64);
    }
    metric("provenance.problems", "count", audit.problems.len() as f64);
    Ok(audit.problems.is_empty())
}

/// Driver aids (APE-264): ABS, traction control and ESC, each against the
/// car without them. Nothing for a car without the tables.
fn driver_aids(def: &CarDefinition) {
    use apex_vehicle::DriverAids;
    let Some((fitted, _)) = Car::new(def.clone()).aids() else { return };
    let with = |on: DriverAids| {
        let mut car = Car::new(def.clone());
        car.set_aids(on);
        car
    };
    let off = DriverAids::OFF;
    println!("\ndriver aids (APE-264): ABS {}, traction control {}, ESC {}", fitted.abs, fitted.tc, fitted.esc);
    for (name, car) in [("aids on", with(DriverAids::default())), ("aids off", with(off))] {
        let s = validation::abs_braking(car, 100.0, 1.0);
        let abs = if s.controlled > 0.0 {
            format!(
                "ABS {:.1} cycles/s over {:.2} s, FL pressure {:.2}..{:.2} of full pedal, front slip {:.1} % mean",
                s.cycle_hz,
                s.controlled,
                s.pressure_range[0],
                s.pressure_range[1],
                s.mean_front_slip * 100.0
            )
        } else {
            "no ABS".into()
        };
        println!("  100-0 km/h, full pedal, {name}: {:.2} m / {:.2} s, {:.2} g (90-20 km/h); {abs}", s.braking.distance, s.braking.time, s.braking.mean_decel);
    }
    let slow = validation::abs_braking_at(with(DriverAids::default()), 100.0, 1.0, 1.0 / 360.0);
    println!("  the same at 360 Hz: {:.2} m, ABS {:.1} cycles/s", slow.braking.distance, slow.cycle_hz);
    println!(
        "  0-100 km/h, full throttle: {:.2} s aids on, {:.2} s off",
        validation::acceleration_with(with(DriverAids::default()), 100.0, 6500.0),
        validation::acceleration_with(with(off), 100.0, 6500.0)
    );
    println!("  split-friction stop from 100 km/h, 1.0 left / 0.3 right:");
    let abs_only = DriverAids { abs: true, tc: false, esc: false };
    for (name, on, steer) in [
        ("all aids, wheel held", DriverAids::default(), false),
        ("all aids, driver steering", DriverAids::default(), true),
        ("ABS alone, wheel held", abs_only, false),
        ("ABS alone, driver steering", abs_only, true),
        ("no aids, wheel held", off, false),
    ] {
        let s = validation::split_mu_braking(with(on), 100.0, 1.0, 0.3, steer);
        println!(
            "    {name:28} {:6.1} m, heading {:+7.1} deg, sideways {:+6.1} m, peak yaw rate {:5.1} deg/s, steering up to {:5.1} deg",
            s.distance, s.heading, s.lateral, s.peak_yaw_rate, s.correction
        );
    }
    let unit = validation::swa_for_03g(def);
    println!("  sine with dwell at 80 km/h (FMVSS 126; 0.3 g at {:.1} deg): yaw rate 1.00 s / 1.75 s after, % of peak (<= 35 / 20), sideways at 1.07 s (>= 1.83 m)", unit.to_degrees());
    for k in [5.0, 6.5, 8.0, 10.0, 13.0] {
        let amplitude = (k * unit).min(270.0_f64.to_radians());
        let row = |on: DriverAids| {
            let r = validation::sine_with_dwell(with(on), amplitude);
            format!("{:6.1} / {:6.1} %, {:.2} m, peak {:5.1} deg/s", r.yaw_after_1s, r.yaw_after_175s, r.lateral_107, r.peak_yaw_rate)
        };
        println!("    x{k:<4} {:5.0} deg: ESC on {}; off {}", amplitude.to_degrees(), row(DriverAids::default()), row(off));
    }
}

/// Torque steer (APE-218): a car driving its fronts through CV joints,
/// the joints' angles at ride height, then the steering-wheel torque
/// holding the wheel straight at full throttle 0-100 km/h, on its own
/// half-shafts and on equal ones of their mean length.
fn torque_steer(def: &CarDefinition) {
    let p = &def.params;
    let Some(cv) = p.front.cv_joints.filter(|_| p.layout().drives(0)) else { return };
    let shift = p.engine.rev_limit_rpm - 300.0;
    let rest = settled(def);
    let angles = [FL, FR].map(|i| rest.corners[i].half_shaft.unwrap_or_default());
    let radius = def.front_tire.loaded_radius(def.static_load(true));
    let lengths = cv.lengths(p.geometry.track_front, radius);
    let own = validation::torque_steer(def, 100.0, shift);
    let mean = 0.5 * (lengths[0] + lengths[1]);
    let equal = validation::torque_steer(&validation::with_half_shafts(def.clone(), [mean; 2]), 100.0, shift);
    println!(
        "torque steer (CV joints, APE-218): inner joints {:.3?} / {:.3?} m, outer {:.3} m inboard; half-shafts {:.2} / {:.2} m, joint angles at rest {:.1} / {:.1} deg inner, {:.1} / {:.1} deg outer",
        cv.inner[0],
        cv.inner[1],
        cv.outer_inboard,
        angles[0].length,
        angles[1].length,
        angles[0].inner_angle.to_degrees(),
        angles[1].inner_angle.to_degrees(),
        angles[0].outer_angle.to_degrees(),
        angles[1].outer_angle.to_degrees(),
    );
    println!(
        "  steering-wheel torque holding it straight, full throttle 0-100 km/h (+ pulls left): mean {:+.2} N m, peak {:.2} N m; equal shafts ({mean:.2} m): mean {:+.2} N m, peak {:.2} N m",
        own.mean, own.peak, equal.mean, equal.peak
    );
}

/// Electric power steering (APE-265), for a car with `[steering.assist]`:
/// how the rack's torque is shared with the driver, then the rim torque
/// with and without the assist in the ramp steer, about the straight ahead
/// and at a full-throttle launch.
fn power_steering(def: &CarDefinition) {
    let Some(a) = &def.params.steering.assist else { return };
    let felt = def.params.steering.felt_column();
    println!(
        "
power steering (APE-265): motor up to {:.0} N m at the rim, {:.0} Hz; column as felt: inertia {:.3} kg m^2, friction {:.2} N m, damping {:.2} N m s/rad",
        a.max_torque, a.bandwidth_hz, felt.inertia, felt.friction, felt.damping
    );
    println!("  driver's torque [N m] for the rack's torque at the rim, at each speed:");
    let racks = [2.0, 5.0, 10.0, 20.0, 30.0, 45.0, 60.0];
    println!("  {:>8} {}", "km/h", racks.map(|r| format!("{r:>6.0}")).join(""));
    for kmh in [0.0, 20.0, 72.0, 100.0, 160.0] {
        let v = kmh / 3.6;
        println!("  {kmh:>8.0} {}", racks.map(|r| format!("{:>6.2}", r - a.split(r, v))).join(""));
    }
    let mut bare = def.clone();
    bare.params.steering.assist = None;
    let (ra, rb) = (validation::ramp_steer(def), validation::ramp_steer(&bare));
    println!(
        "  ramp steer at 72 km/h, rim torque assisted (unassisted): {:.2} ({:.2}) N m at 0.5 g, peak {:.2} ({:.2}) N m at {:.2} g",
        ra.torque_at_half_g, rb.torque_at_half_g, ra.torque_peak, rb.torque_peak, ra.torque_peak_ay
    );
    let (oa, ob) = (validation::on_centre(def), validation::on_centre(&bare));
    println!(
        "  on centre at 100 km/h: {:.2} ({:.2}) N m at 0.1 g (rack {:.2}), gradient 0-0.1 g {:.1} ({:.1}) N m/g, {:.3} ({:.3}) N m/deg of rim",
        oa.torque_at_tenth_g, ob.torque_at_tenth_g, oa.rack_at_tenth_g, oa.gradient, ob.gradient, oa.per_degree, ob.per_degree
    );
    if def.params.layout().drives(0) {
        let shift = def.params.engine.rev_limit_rpm - 300.0;
        let (ta, tb) = (validation::torque_steer(def, 100.0, shift), validation::torque_steer(&bare, 100.0, shift));
        println!(
            "  holding it straight, full throttle 0-100 km/h: mean {:+.2} ({:+.2}) N m, peak {:.2} ({:.2}) N m",
            ta.mean, tb.mean, ta.peak, tb.peak
        );
    }
}

/// The brakes (APE-188): the hardware's pressures and torques, then
/// repeated hard stops from ambient (`validation::repeated_stops`): disc
/// temperatures rising and settling, the stopping distance with the pads'
/// friction (cold bite, the window, fade). Logged to brake_fade.csv.
fn brake_fade(def: &CarDefinition, out_dir: &Path) -> Result<(), Box<dyn Error>> {
    let b = &def.params.brakes;
    println!("\nbrakes (APE-188):");
    let (Some(pf), Some(pr), Some(front), Some(rear)) = (b.line_pressure(true), b.line_pressure(false), &b.front, &b.rear) else {
        println!(
            "  constant friction (compact [brakes]): {:.0} N m at full pedal, {:.0} % front; no temperatures",
            b.max_torque(),
            b.front_bias() * 100.0
        );
        return Ok(());
    };
    println!(
        "  full pedal: {:.1} / {:.1} bar front / rear, {:.0} / {:.0} N m a wheel with the pads in their window: {:.0} N m, {:.1} % front",
        pf / 1e5,
        pr / 1e5,
        b.nominal_wheel_torque(true),
        b.nominal_wheel_torque(false),
        b.max_torque(),
        b.front_bias() * 100.0
    );
    for (name, a) in [("front", front), ("rear", rear)] {
        let (lo, hi) = a.pad.window();
        let cold = a.pad.mu(Ambient::default().air) / a.pad.nominal_mu();
        println!(
            "  {name}: window {:.0}-{:.0} degC at mu {:.2}; at 20 degC {:.0} % of it; warm start {:.0} degC",
            lo - ZERO_CELSIUS,
            hi - ZERO_CELSIUS,
            a.pad.nominal_mu(),
            cold * 100.0,
            a.warm().disc - ZERO_CELSIUS
        );
    }

    let test = validation::FadeTest::standard(def);
    let mut channels = vec![Channel::new("time", "s"), Channel::new("speed", "m/s"), Channel::new("brake", "-"), Channel::new("long_accel", "g")];
    for c in ["fl", "rl"] {
        channels.push(Channel::new(format!("disc_{c}"), "degC"));
        channels.push(Channel::new(format!("pad_{c}"), "degC"));
        channels.push(Channel::new(format!("friction_{c}"), "-"));
        channels.push(Channel::new(format!("brake_power_{c}"), "kW"));
        channels.push(Channel::new(format!("hub_heat_{c}"), "W"));
        channels.push(Channel::new(format!("caliper_{c}"), "degC"));
        channels.push(Channel::new(format!("vapour_{c}"), "cm3"));
        channels.push(Channel::new(format!("pedal_travel_{c}"), "-"));
        channels.push(Channel::new(format!("pad_left_{c}"), "mm"));
    }
    let mut rec = Recorder::new(channels);
    let mut row = Vec::new();
    let mut k = 0usize;
    let mut cold = Car::new(def.clone());
    cold.set_brake_temperatures(Ambient::default().air);
    let mut log = |t: f64, car: &Car, c: &Controls, out: &CarOutput| {
        k += 1;
        if !k.is_multiple_of(10) {
            return;
        }
        row.clear();
        row.extend([t, car.body_velocity().x, c.brake, out.acceleration.x / GRAVITY]);
        let temps = car.brake_temperatures().expect("hardware brakes have temperatures");
        for i in [FL, RL] {
            let b = &out.corners[i].brake;
            let s = temps[i];
            row.extend([s.disc - ZERO_CELSIUS, s.pad - ZERO_CELSIUS, b.friction, b.power / 1e3, b.hub_heat]);
            row.extend([s.caliper - ZERO_CELSIUS, s.vapour * 1e6, b.pedal_travel, b.pad_left.unwrap_or(0.0) * 1e3]);
        }
        rec.record(&row);
    };
    let stops = validation::repeated_stops(cold, &test, &mut log);
    save(&rec, out_dir, "brake_fade.csv")?;
    let warm = validation::repeated_stops(Car::new(def.clone()), &validation::FadeTest { stops: 1, ..test }, |_, _, _, _| {})[0];
    let boiling = b.boiling_point().map_or("no fluid boil modelled".to_owned(), |t| format!("fluid boils at {:.0} degC", t - ZERO_CELSIUS));
    println!(
        "  {} stops from {:.0} km/h, pedal {:.2} (1 g of brake torque in the window), {:.0} s at speed before each; from 20 degC (FL disc, pad, caliper; RL disc); {boiling}:",
        test.stops,
        test.speed * 3.6,
        test.pedal,
        test.cruise
    );
    let header = || {
        println!(
            "    {:>4} {:>18} {:>8} {:>8} {:>8} {:>7} {:>7} {:>9} {:>10} {:>9}",
            "stop", "disc start..peak", "pad", "caliper", "rear", "vapour", "pedal", "friction", "distance", "decel"
        );
    };
    let row = |label: &str, s: &validation::Stop| {
        println!(
            "    {label:>4} {:>8.0}..{:<5.0} C {:>6.0} C {:>6.0} C {:>6.0} C {:>4.1} cm3 {:>5.0} % {:>9.3} {:>8.1} m {:>7.3} g",
            s.disc_start - ZERO_CELSIUS,
            s.disc_peak - ZERO_CELSIUS,
            s.pad_peak - ZERO_CELSIUS,
            s.caliper_peak - ZERO_CELSIUS,
            s.rear_disc_peak - ZERO_CELSIUS,
            s.vapour_peak * 1e6,
            s.travel_peak * 100.0,
            s.friction,
            s.distance,
            s.mean_decel
        );
    };
    header();
    for (n, s) in stops.iter().enumerate() {
        row(&format!("{}", n + 1), s);
    }
    row("warm", &warm);
    for (k, s) in [(1, stops.first()), (stops.len(), stops.last())] {
        let Some(s) = s else { continue };
        metric(format!("brakes.fade.stop_{k}.distance"), "m", s.distance);
        metric(format!("brakes.fade.stop_{k}.mean_decel"), "g", s.mean_decel);
        metric(format!("brakes.fade.stop_{k}.disc_peak"), "degC", s.disc_peak - ZERO_CELSIUS);
        metric(format!("brakes.fade.stop_{k}.pad_peak"), "degC", s.pad_peak - ZERO_CELSIUS);
    }
    metric("brakes.fade.hottest_disc", "degC", stops.iter().map(|s| s.disc_peak).fold(f64::NEG_INFINITY, f64::max) - ZERO_CELSIUS);
    metric("brakes.fade.longest_stop", "m", stops.iter().map(|s| s.distance).fold(0.0, f64::max));

    // APE-222: the same with fluid that has taken up water and pads worn
    // to 2 mm: the calipers run hotter and the fluid boils sooner.
    if let Some(fluid) = b.fluid {
        let mut wet = def.clone();
        if let Some(f) = &mut wet.params.brakes.fluid {
            f.water_percent = apex_vehicle::brakes::WET_WATER_PERCENT;
        }
        let mut car = Car::new(wet);
        car.set_brake_temperatures(Ambient::default().air);
        if car.pad_thickness().is_some() {
            car.set_pad_thickness(Some([2e-3; 4]));
        }
        let stops = validation::repeated_stops(car, &test, |_, _, _, _| {});
        let floored = stops.iter().position(|s| s.travel_peak >= 0.99).map_or(f64::NAN, |k| (k + 1) as f64);
        metric("brakes.wet_worn.first_floored_stop", "stop", floored);
        metric("brakes.wet_worn.longest_stop", "m", stops.iter().map(|s| s.distance).fold(0.0, f64::max));
        println!(
            "  the same, the fluid wet ({:.1} % water: boils at {:.0} degC) and the pads worn to 2 mm:",
            apex_vehicle::brakes::WET_WATER_PERCENT,
            fluid.wet_boiling_point_c
        );
        header();
        for (n, s) in stops.iter().enumerate() {
            row(&format!("{}", n + 1), s);
        }
        // APE-238: the same wet run on a pedal read as travel (a load-cell
        // pedal's long pedal moved into force), pushed to the same pressure
        // on a sound circuit: the vapour takes up the top of the pedal.
        let reserve = apex_vehicle::brakes::DEFAULT_PEDAL_RESERVE;
        let mut wet = def.clone();
        if let Some(f) = &mut wet.params.brakes.fluid {
            f.water_percent = apex_vehicle::brakes::WET_WATER_PERCENT;
        }
        let mut car = Car::new(wet);
        car.set_brake_temperatures(Ambient::default().air);
        car.set_brake_pedal(apex_vehicle::PedalSensor::Travel { reserve });
        if car.pad_thickness().is_some() {
            car.set_pad_thickness(Some([2e-3; 4]));
        }
        let travel = validation::FadeTest { pedal: test.pedal / (1.0 + reserve), ..test };
        let stops = validation::repeated_stops(car, &travel, |_, _, _, _| {});
        println!("  the same on a pedal read as travel (its stop {:.0} % past full; pedal {:.2}, the same pressure sound):", reserve * 100.0, travel.pedal);
        header();
        for (n, s) in stops.iter().enumerate().skip(11) {
            row(&format!("{}", n + 1), s);
        }
        // Heat soak: after the dry run's 20 stops, parked (no airflow).
        let mut parked = Car::new(def.clone());
        parked.set_brake_temperatures(Ambient::default().air);
        let (_, mut car) = validation::repeated_stops_car(parked, &test, |_, _, _, _| {});
        let (mut caliper, mut vapour, mut at) = (0.0f64, 0.0f64, 0.0);
        for n in 0..(300.0 / RIG_DT).round() as usize {
            car.step(&Controls::default(), RIG_DT);
            let s = car.brake_temperatures().expect("hardware brakes have temperatures")[FL];
            if s.caliper > caliper {
                (caliper, at) = (s.caliper, (n + 1) as f64 * RIG_DT);
            }
            vapour = vapour.max(s.vapour);
        }
        metric("brakes.soak.caliper_peak", "degC", caliper - ZERO_CELSIUS);
        metric("brakes.soak.vapour_peak", "cm3", vapour * 1e6);
        println!(
            "  parked after the 20 stops (heat soak, 300 s): FL caliper peaks at {:.0} degC after {at:.0} s, vapour up to {:.1} cm3",
            caliper - ZERO_CELSIUS,
            vapour * 1e6
        );
    }
    Ok(())
}

/// Grip limit, steering torque and braking with warm and cold tires, and a
/// skidpad warming cold tires (estimated thermal model, `apex_tire::thermal`).
fn tire_temperatures(def: &CarDefinition) {
    println!("\ntire temperatures (estimated model): ramp steer at 20 m/s and full braking from 100 km/h");
    println!("  {:<22} {:>7} {:>9} {:>9} {:>11} {:>9} {:>9}", "tires", "max g", "Nm@0.5g", "Nm@1.0g", "peak Nm @g", "100-0 m", "decel g");
    let cases: [(&str, Option<f64>); 4] =
        [("warm (optimum)", None), ("20 degC (cold)", Some(20.0)), ("5 degC (cold)", Some(5.0)), ("thermal grip off", Some(-1.0))];
    for (name, start) in cases {
        let car = || {
            let mut car = Car::new(def.clone());
            match start {
                Some(c) if c < 0.0 => car.set_thermal_grip(false),
                Some(c) => {
                    car.set_ambient(Ambient::from_celsius(c, c + 5.0));
                    car.set_tire_temperatures(c + ZERO_CELSIUS);
                }
                None => {}
            }
            car
        };
        let r = validation::ramp_steer_with(car());
        let b = validation::braking_with(car(), 100.0);
        println!(
            "  {name:<22} {:>7.3} {:>9.2} {:>9.2} {:>6.2} @{:.2} {:>9.2} {:>9.3}",
            r.max_ay, r.torque_at_half_g, r.torque_at_1g, r.torque_peak, r.torque_peak_ay, b.distance, b.mean_decel
        );
    }

    // Skidpad: 3.5 deg road-wheel steer held at 20 m/s (~1 g), from 20 degC.
    let mut car = Car::new(def.clone());
    car.set_tire_temperatures(Ambient::default().air);
    const SPEED: f64 = 20.0;
    car.set_speed(SPEED);
    let sw = def.params.steering.steering_wheel_for(3.5_f64.to_radians());
    println!("  skidpad 20 m/s, 3.5 deg road-wheel steer, tires from 20 degC (outside tires):");
    println!("    {:>5}  {:>6}  {:>7}  {:>17}  {:>11}  {:>7}", "t s", "lat g", "torque", "surface FR/RR C", "grip FR/RR", "FR kPa");
    for ms in 0..=300_000u32 {
        let err = SPEED - car.body_velocity().x;
        let c = Controls { steering_wheel_angle: sw, throttle: (0.5 * err).clamp(0.0, 1.0), brake: (-0.5 * err).clamp(0.0, 1.0), clutch: None };
        let out = car.step(&c, 1e-3);
        let print_every = if ms <= 60_000 { 10_000 } else { 60_000 };
        if ms % print_every == 0 {
            let (fr, rr) = (car.wheel(FR), car.wheel(RR));
            println!(
                "    {:5.0}  {:6.3}  {:7.2}  {:8.1}/{:<8.1}  {:.3}/{:.3}  {:7.0}",
                f64::from(ms) / 1e3,
                out.acceleration.y / GRAVITY,
                -out.steering_torque,
                fr.thermal().surface - ZERO_CELSIUS,
                rr.thermal().surface - ZERO_CELSIUS,
                out.corners[FR].wheel.thermal_grip,
                out.corners[RR].wheel.thermal_grip,
                fr.pressure() / 1e3
            );
        }
    }
}

/// Prints the validation table; an error if any target fails.
fn validate(def: &CarDefinition, car_file: &str, targets: &[validation::Target], variant: bool) -> Result<(), Box<dyn Error>> {
    let m = validation::measure(def);
    let layout = def.params.layout();
    if variant {
        println!("\nvalidation (the FF1600 driving its {} wheels, built in code: estimates only; docs/VALIDATION.md):", layout_name(layout));
    } else {
        println!("\nvalidation ({car_file} targets; sources in docs/VALIDATION.md):");
    }
    let mut failed = 0;
    for (t, v, ok) in validation::check(targets, &m) {
        failed += usize::from(!ok);
        if let Ok(mut s) = SUMMARY.lock() {
            let target = RigTarget { min: t.min, max: t.max, basis: t.basis.label().into(), source: t.source.into() };
            s.add_judged(format!("validation.{}", snake(&format!("{:?}", t.key))), t.unit, v, target);
        }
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
    for (name, unit, v) in [
        ("ramp_torque_half_g", "N m", r.torque_at_half_g),
        ("ramp_torque_1g", "N m", r.torque_at_1g),
        ("ramp_torque_peak", "N m", r.torque_peak),
        ("ramp_torque_peak_at", "g", r.torque_peak_ay),
        ("step_steer_torque", "N m", s.torque),
        ("step_steer_yaw_rate", "deg/s", s.yaw_rate),
        ("braking_100_time", "s", m.braking.time),
        // The full-pedal stop, unbanded since APE-375 (the targets judge
        // the best constant pedal's: `threshold_braking_100`, `_decel`).
        ("braking_distance_100", "m", m.braking.distance),
        ("mean_braking_decel", "g", m.braking.mean_decel),
        ("threshold_pedal", "-", m.threshold_pedal),
        ("zero_to_100_launched", "s", m.zero_to_100_launched),
        ("understeer_speed_held", "deg/g", m.on_power.held),
        ("understeer_on_power", "deg/g", m.on_power.pulled),
    ] {
        metric(format!("validation.{name}"), unit, v);
    }
    println!(
        "  peak power at {:.0} rpm; steering torque {:.1} N m at 0.5 g, {:.1} N m at 1.0 g, peak {:.1} N m at {:.2} g (grip {:.2} g); step steer {:.1} N m",
        m.peak_power_rpm, r.torque_at_half_g, r.torque_at_1g, r.torque_peak, r.torque_peak_ay, r.max_ay, s.torque
    );
    println!(
        "  braking 100-0: {:.2} s; step steer yaw rate {:.1} deg/s (neutral {:.1})",
        m.braking.time, s.yaw_rate, s.neutral_yaw_rate
    );
    println!(
        "  100-0 at full pedal {:.2} m, at the best constant pedal ({:.2}) {:.2} m ({:.2} g, 90-20 km/h); 0-100 at full throttle {:.2} s, the throttle at peak slip {:.2} s",
        m.braking.distance, m.threshold_pedal, m.threshold_braking.distance, m.threshold_braking.mean_decel, m.zero_to_100, m.zero_to_100_launched
    );
    println!(
        "  understeer {:+.2} deg/g speed held, {:+.2} driving 0.25 g; rim torque holding it straight 0-100: mean {:+.2} N m, peak {:.2}",
        m.on_power.held, m.on_power.pulled, m.torque_steer.mean, m.torque_steer.peak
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

/// What the driven wheels are called in the printout.
fn layout_name(layout: DriveLayout) -> &'static str {
    match layout {
        DriveLayout::Rear => "rear",
        DriveLayout::Front => "front",
        DriveLayout::All => "all-wheel",
    }
}

/// The driven axles' left wheels (RL for rear drive): what the slip ratios
/// are read from.
fn driven_left(def: &CarDefinition) -> Vec<usize> {
    def.params.layout().corners().iter().copied().filter(|&i| i % 2 == 0).collect()
}

/// Highest slip ratio among the driven axles' left wheels.
fn driven_slip(def: &CarDefinition, out: &CarOutput) -> f64 {
    driven_left(def).into_iter().map(|i| out.corners[i].wheel.slip_ratio).fold(f64::NEG_INFINITY, f64::max)
}

fn col(rec: &Recorder, name: &str) -> Vec<f64> {
    rec.column(rec.channel_index(name).expect("channel exists")).collect()
}

fn step_steer(mut car: Car) -> Recorder {
    const SPEED: f64 = 25.0;
    const STEP_AT: f64 = 1.0;
    let road_deg: f64 = 3.0;
    let sw = car.definition().params.steering.steering_wheel_for(road_deg.to_radians());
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
        .map(|(s, a)| (*a, p.steering.rack_angle_deg(*s) / p.steering.ratio - kin(*a)))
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

/// Understeer gradient off power (speed held) and on power (0.25 g of
/// drive at a steady 20 m/s, against a pull at the CG).
fn power_understeer(def: &CarDefinition) {
    let (off, on) = (validation::ramp_gradient(def, 0.0), validation::ramp_gradient(def, 0.25));
    println!("understeer gradient on power (ramp steer at 20 m/s, 0.1-0.4 g): {off:+.2} deg/g speed held, {on:+.2} deg/g driving 0.25 g (pulled at the CG)");
}

/// All-wheel drive: the share of the drive torque on the front axle and
/// how often the centre's clutch holds, pulling away (full throttle, 2 s,
/// no upshift) and cruising at 100 km/h.
fn centre_split(def: &CarDefinition) {
    let p = &def.params;
    let Some(c) = &p.centre_diff else { return };
    let measure = |car: &mut Car, seconds: f64, controls: &dyn Fn(&Car) -> Controls| {
        let dt = FixedStep::from_rate_hz(PHYSICS_HZ, 1).dt();
        let (mut torque, mut held, mut n) = ([0.0; 2], 0.0, 0.0);
        for i in 0..(seconds / dt) as usize {
            let out = car.step(&controls(car), dt);
            if i as f64 * dt >= 0.5 * seconds {
                torque = [torque[0] + out.drivetrain.axle_torques[0], torque[1] + out.drivetrain.axle_torques[1]];
                held += f64::from(u8::from(out.drivetrain.centre_locked));
                n += 1.0;
            }
        }
        // The front's share at the centre (its torque less its own ratio).
        let front = torque[0] / c.front_ratio;
        (100.0 * front / (front + torque[1]), 100.0 * held / n)
    };
    let mut car = Car::new(def.clone());
    let (launch, launch_held) = measure(&mut car, 2.0, &|_| Controls { throttle: 1.0, ..Default::default() });
    let mut car = Car::new(def.clone());
    car.set_speed(100.0 / 3.6);
    let (cruise, cruise_held) = measure(&mut car, 3.0, &|car| {
        let (throttle, brake) = hold_speed(car, 100.0 / 3.6);
        Controls { throttle, brake, ..Default::default() }
    });
    println!(
        "centre differential ({:.0}% front open, front ratio {:.4}): front share of the drive {launch:.1}% pulling away in first (held {launch_held:.0}% of steps), {cruise:.1}% cruising at 100 km/h (held {cruise_held:.0}%)",
        c.front_share * 100.0,
        c.front_ratio
    );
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
    metric("braking_30.distance", "m", distance);
    metric("braking_30.time", "s", t);
    metric("braking_30.peak_decel", "g", -peak);
    metric("braking_30.first_lock", "ms", first_lock.map_or(f64::NAN, |(_, t)| t * 1e3));
    rec
}

fn acceleration(mut car: Car) -> Recorder {
    // Up a gear 300 rpm short of the limiter (6500 in the FF1600), once
    // the driven wheels hook up (a spinning wheel's rpm is not the car's
    // speed).
    let shift_rpm = car.definition().params.engine.rev_limit_rpm - 300.0;
    let dt = FixedStep::from_rate_hz(PHYSICS_HZ, 1).dt();
    let layout = car.definition().params.layout();
    let driven = layout.corners();
    let lead = if layout == DriveLayout::Front { FL } else { RL };
    let mut rec = Recorder::new(vec![
        Channel::new("time", "s"),
        Channel::new("speed", "km/h"),
        Channel::new("rpm", "rpm"),
        Channel::new("gear", "-"),
        Channel::new("long_accel", "g"),
        Channel::new(format!("slip_ratio_{}", ["fl", "fr", "rl", "rr"][lead]), "-"),
    ]);
    let mut marks: Vec<String> = Vec::new();
    let mut next_mark = [50.0, 100.0, 160.0].into_iter().peekable();
    let mut last_gear = 1;
    let mut t = 0.0;
    while t < 40.0 {
        let out = car.step(&Controls { throttle: 1.0, ..Default::default() }, dt);
        let spin = driven.iter().map(|&i| out.corners[i].wheel.slip_ratio).fold(f64::NEG_INFINITY, f64::max);
        if out.drivetrain.rpm > shift_rpm && spin < 0.2 {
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
            metric(format!("acceleration.zero_to_{m:.0}"), "s", t);
            next_mark.next();
        }
        rec.record(&[t, kmh, out.drivetrain.rpm, out.drivetrain.gear as f64, out.acceleration.x / GRAVITY, out.corners[lead].wheel.slip_ratio]);
        t += dt;
    }
    println!("acceleration: {}; top speed after 40 s {:.0} km/h", marks.join(", "), car.body_velocity().x * 3.6);
    metric("acceleration.top_speed_40s", "km/h", car.body_velocity().x * 3.6);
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
    let (h, l, bias) = (p.mass.cg_height, p.geometry.wheelbase, p.brakes.front_bias());
    let rest = settled(def);
    let car = Car::new(def.clone());
    let model = |c: usize| {
        let k = car.corner_kinematics(c);
        if k.is_spatial() {
            "3D wishbones and tie rod solved at each travel"
        } else if k.is_linkage() {
            "front-view wishbones solved at each travel, side view about a fixed IC"
        } else {
            "linearised about ride height"
        }
    };
    println!("suspension kinematics (front: {}; rear: {}); ride-height values:", model(FL), model(RL));
    for (front, axle, tire) in [
        (true, &p.front, &def.front_tire),
        (false, &p.rear, &def.rear_tire),
    ] {
        let g = def.axle_geometry(front);
        let hop = ((axle.wheel_rate + tire.structure.vertical_stiffness) / axle.unsprung_mass).sqrt() / std::f64::consts::TAU;
        metric(format!("kinematics.wheel_hop_{}", if front { "front" } else { "rear" }), "Hz", hop);
        let driven = p.layout().drives(usize::from(!front));
        let anti = if front {
            let mut a = format!("anti-dive {:.0}%", 100.0 * g.anti_brake(bias, h, l));
            if driven {
                let radius = tire.loaded_radius(rest.corners[FL].fz);
                a += &format!(", anti-lift on power {:.0}%", 100.0 * g.anti_squat(radius, h, l));
            }
            a
        } else if driven {
            let radius = tire.loaded_radius(rest.corners[RL].fz);
            format!(
                "anti-lift {:.0}%, anti-squat {:.0}%",
                100.0 * g.anti_brake(1.0 - bias, h, l),
                100.0 * g.anti_squat(radius, h, l)
            )
        } else {
            format!("anti-lift {:.0}%", 100.0 * g.anti_brake(1.0 - bias, h, l))
        };
        println!(
            "  {} roll centre {:.0} mm, camber gain {:+.2} deg/10 mm, bump steer {:+.2} deg/10 mm, {anti}; wheel hop {hop:.1} Hz",
            if front { "front" } else { "rear " },
            g.roll_centre_height * 1e3,
            g.camber_gain().to_degrees() * 0.01,
            axle.bump_steer_deg_per_m * 0.01,
        );
        // Static toe (APE-381), + = in, and the left wheel's at rest (its
        // ISO steer, negated: compliance and the rest travel on top).
        let at_rest = -rest.corners[if front { FL } else { RL }].steer_angle.to_degrees();
        metric(format!("kinematics.toe_at_rest_{}", if front { "front" } else { "rear" }), "deg", at_rest);
        println!(
            "        static camber {:+.2} deg, toe {:+.3} deg a wheel (+ = in; {:+.2} mm over both wheels at the tire's diameter), {at_rest:+.3} at rest",
            axle.static_camber_deg,
            axle.static_toe_deg,
            2.0 * axle.static_toe_deg.to_radians().tan() * 2.0 * tire.mf.unloaded_radius * 1e3,
        );
        hardpoints(def, front);
        curves(def, &car, front);
        compliance_table(axle);
    }
    rubber_loops(def);
    steering_gear(def, &car);
    println!();
}

/// Compliance steer and camber (APE-237) against the lateral force
/// pushing the tire inboard (and the braking force), left wheel.
fn compliance_table(axle: &apex_vehicle::params::AxleParams) {
    let Some(k) = axle.compliance else { return };
    let at = |fx: f64, fy: f64| {
        let (steer, camber) = k.deflection(true, fx, fy);
        // Left wheel: toe-out steers left (+), top outward is +.
        format!("{:+.3} / {:+.3}", steer.to_degrees(), camber.to_degrees())
    };
    println!(
        "        compliance: toe-out {:+.3} deg/kN lateral (inboard), {:+.3} deg/kN braking, camber {:+.3} deg/kN lateral; toe-out / camber deg:",
        k.lateral_toe_deg_per_kn, k.braking_toe_deg_per_kn, k.lateral_camber_deg_per_kn
    );
    println!(
        "          lateral 1 / 2 / 3 / 4 kN: {}, {}, {}, {}; braking 2 / 4 kN: {}, {}",
        at(0.0, -1e3),
        at(0.0, -2e3),
        at(0.0, -3e3),
        at(0.0, -4e3),
        at(-2e3, 0.0),
        at(-4e3, 0.0)
    );
}

/// A progressive rack (APE-274): the gear against steering-wheel angle,
/// each wheel's angle and gear at the car's ride height, and the turns from
/// lock to lock against a constant on-centre gear's.
fn progressive_gear(car: &Car) {
    let s = &car.definition().params.steering;
    if s.progressive.is_none() {
        return;
    }
    let lock = s.lock();
    let constant = s.max_wheel_angle_deg.to_radians() * s.ratio;
    println!(
        "progressive rack: {:.0} deg to the lock, {:.2} turns lock to lock (a constant {:.1}:1 would need {:.0} deg, {:.2} turns)",
        lock.to_degrees(),
        lock / std::f64::consts::PI,
        s.ratio,
        constant.to_degrees(),
        constant / std::f64::consts::PI
    );
    println!("  wheel deg   gear   mean road deg   left deg  right deg   gear left  gear right");
    let every = (0..).map(|k| 40.0 * f64::from(k)).take_while(|d| *d < lock.to_degrees() - 10.0);
    for deg in every.chain([lock.to_degrees()]) {
        let sw = deg.to_radians();
        let [(l, gl), (r, gr)] = car.front_steer(sw);
        println!(
            "  {:>9.0}   {:>5.2}   {:>13.2}   {:>8.2}  {:>9.2}   {:>9.2}  {:>10.2}",
            deg,
            s.ratio / s.pitch(sw),
            s.road_wheel(sw).to_degrees(),
            l.to_degrees(),
            r.to_degrees(),
            1.0 / gl,
            1.0 / gr
        );
    }
}

/// The steering gear (APE-223). Through a rack: each front wheel's angle
/// and gear (steering-wheel angle per road-wheel angle, at that angle)
/// against the steering-wheel angle at ride height, the Ackermann % the
/// pair gives (`apex_vehicle::steering::ackermann_fraction`: 100 % aims
/// both at one point on the rear axle's line), and the bump steer at the
/// lock; otherwise the file's ratio and Ackermann.
fn steering_gear(def: &CarDefinition, car: &Car) {
    let s = &def.params.steering;
    progressive_gear(car);
    let Some(rack) = car.rack() else {
        println!("steering: ratio {:.1}, {:.0} % Ackermann, lock {:.0} deg (car file)", s.ratio, 100.0 * s.ackermann, s.max_wheel_angle_deg);
        return;
    };
    let (ratio, ackermann) = def.rack_values().expect("a rack");
    let g = &def.params.geometry;
    println!(
        "steering through the rack: {:.1} mm per turn, {:+.1} mm of rack at the lock ({:.0} deg at the wheel); \
         ratio {ratio:.2} on centre (file {:.2}), Ackermann {:.1} % at the lock (file {:.0} %)",
        s.rack_travel_per_rev.unwrap_or(0.0) * 1e3,
        rack.position(rack.lock) * 1e3,
        rack.lock.to_degrees(),
        s.ratio,
        100.0 * ackermann,
        100.0 * s.ackermann
    );
    println!("  wheel deg   inner deg  outer deg   gear inner  gear outer   Ackermann");
    for k in 0..=10 {
        // The Ackermann on centre is the limit at a small angle.
        let sw = rack.lock * f64::from(k).max(0.02) / 10.0;
        let [(inner, gi), (outer, go)] = def.rack_steer(sw).expect("a rack");
        println!(
            "  {:>9.0}   {:>9.2}  {:>9.2}   {:>10.2}  {:>10.2}   {:>7.1} %",
            sw.to_degrees(),
            inner.to_degrees(),
            outer.to_degrees(),
            1.0 / gi,
            1.0 / go,
            100.0 * apex_vehicle::steering::ackermann_fraction(inner, outer, g.wheelbase, g.track_front)
        );
    }
    // Bump steer at the lock: toe change of each wheel over +-20 mm.
    let x = rack.position(rack.lock);
    let toe = |c: usize, q: f64| {
        let k = car.corner_kinematics(c);
        (k.pose_with_rack(q, x).steer - k.pose_with_rack(0.0, x).steer).to_degrees()
    };
    println!(
        "  bump steer at the lock (left turn), deg at -20 / +20 mm: inner {:+.3} / {:+.3}, outer {:+.3} / {:+.3} (centred {:+.3} / {:+.3})",
        toe(FL, -0.02),
        toe(FL, 0.02),
        toe(FR, -0.02),
        toe(FR, 0.02),
        car.corner_kinematics(FL).pose(-0.02).steer.to_degrees(),
        car.corner_kinematics(FL).pose(0.02).steer.to_degrees()
    );
    // How the steering yields (APE-252), on centre.
    if let Some(k) = s.stiffness.filter(|k| !k.is_rigid()) {
        let (shared, rod) = k.compliance(rack.per_rad);
        let spr = car.corner_kinematics(FL).pose(0.0).steer_per_rack;
        let fmt = |v: Option<f64>, unit: &str| v.map_or("rigid".to_string(), |v| format!("{v:.3e} {unit}"));
        println!(
            "  stiffness: column {}, rack {}, tie rods {}; at the rim {:.1} N m/deg (column and rack mounts), \
             toe per 100 N m of one wheel's kingpin moment {:.3} deg ({:.3} the tie rod's)",
            fmt(k.column, "N m/rad"),
            fmt(k.rack, "N/m"),
            fmt(k.tie_rod, "N/m"),
            if shared > 0.0 { (rack.per_rad * rack.per_rad / shared).to_radians() } else { f64::INFINITY },
            (100.0 * (shared + rod) * spr * spr).to_degrees(),
            (100.0 * rod * spr * spr).to_degrees()
        );
    }
}

/// How far the steering has yielded (APE-252) at steering-wheel angle
/// `sw`, as the car output `c` reports it: the rack's shift at each front
/// wheel, the road-wheel angle it takes off, and the gear from the rim to
/// the mean front wheel against the rigid steering's.
fn steering_yield(car: &Car, sw: f64, c: &[CornerOutput; 4]) {
    let Some(rack) = car.rack() else { return };
    if c[FL].rack_yield == 0.0 && c[FR].rack_yield == 0.0 {
        return;
    }
    let x = rack.position(sw);
    let angle = |i: usize, y: f64| car.corner_kinematics(i).pose_with_rack(c[i].travel, x + y).steer;
    let lost = [FL, FR].map(|i| angle(i, c[i].rack_yield) - angle(i, 0.0));
    let mean = |y: [f64; 2]| 0.5 * (angle(FL, y[0]) + angle(FR, y[1]));
    let rigid = mean([0.0; 2]);
    let yielded = mean([c[FL].rack_yield, c[FR].rack_yield]);
    println!(
        "  steering yield: rack {:+.3} / {:+.3} mm at left / right wheel, road wheels {:+.3} / {:+.3} deg ({:+.2} deg at the rim); \
         rim to mean front wheel {:.2}:1 (rigid {:.2}:1), steering torque {:.2} N m",
        c[FL].rack_yield * 1e3,
        c[FR].rack_yield * 1e3,
        lost[0].to_degrees(),
        lost[1].to_degrees(),
        (0.5 * (c[FL].rack_yield + c[FR].rack_yield) / rack.per_rad).to_degrees(),
        sw / yielded,
        sw / rigid,
        c[FL].kingpin_moment * c[FL].kingpin_gear + c[FR].kingpin_moment * c[FR].kingpin_gear
    );
}

/// The 3D hardpoints of an axle's left corner (given, or built from the
/// linkage and the linear model), as a car file's `[*.hardpoints]` would
/// give them: x ahead of the axle line, y left of the centreline, z above
/// the ground [mm].
fn hardpoints(def: &CarDefinition, front: bool) {
    let p = &def.params;
    let g = def.axle_geometry(front);
    let Ok(Some(h)) = g.hardpoints(front) else { return };
    let given = if front { &p.front } else { &p.rear }.hardpoints.is_some();
    let h = h.shifted(Vec3::new(0.0, 0.5 * g.track, 0.0));
    let mm = |v: Vec3| format!("[{:>6.1}, {:>6.1}, {:>6.1}]", v.x * 1e3, v.y * 1e3, v.z * 1e3);
    println!(
        "        hardpoints ({}), left side, mm [ahead of axle, left of centreline, above ground]:",
        if given { "given" } else { "built from the linkage and the linear model" }
    );
    for (name, w) in [("lower", &h.lower), ("upper", &h.upper)] {
        // Plan-view sweep of the pivot axis: positive = front pivot
        // further inboard (APE-237).
        let d = w.front - w.rear;
        println!(
            "          {name} wishbone: pivots {} {}, ball joint {}; plan-view sweep {:+.1} deg",
            mm(w.front),
            mm(w.rear),
            mm(w.ball_joint),
            (-d.y).atan2(d.x).to_degrees()
        );
    }
    println!(
        "          {}: inner {}, outer {} ({:.0} mm long)",
        if front { "tie rod" } else { "toe link" },
        mm(h.tie_rod[0]),
        mm(h.tie_rod[1]),
        (h.tie_rod[1] - h.tie_rod[0]).length() * 1e3
    );
}

/// Bump-rubber hysteresis loops: each axle's rubber squashed 10 and 20 mm
/// past its gap and released, the travel following half a cosine each way
/// over 0.2 s (a kerb strike's pace), stepped at 1 kHz and at 360 Hz: the
/// work in and back and what one cycle loses.
fn rubber_loops(def: &CarDefinition) {
    let p = &def.params;
    let mut lines = Vec::new();
    for (name, axle) in [("front", &p.front), ("rear", &p.rear)] {
        let Some(b) = axle.bump_stop else { continue };
        if b.hysteresis == 0.0 && b.damping == 0.0 {
            lines.push(format!("  {name}: elastic (no hysteresis)"));
            continue;
        }
        let cycle_over = |depth: f64, hz: f64, period: f64| {
            let n = (period * hz).round() as usize;
            let travel = |k: usize| b.gap + 0.5 * depth * (1.0 - (std::f64::consts::TAU * k as f64 / n as f64).cos());
            let (mut h, mut f) = (0.0, 0.0);
            let (mut put, mut back) = (0.0, 0.0);
            for k in 1..=n {
                let (q0, q) = (travel(k - 1), travel(k));
                h = b.hysteresis_force(h, q, q - q0);
                // As the car has it: the damping on the step's rate, the
                // sum pushing only.
                let f2 = (b.force(q) + h + b.damping_force(q, (q - q0) * hz)).max(0.0);
                let w = 0.5 * (f + f2) * (q - q0);
                if q > q0 { put += w } else { back -= w }
                f = f2;
            }
            (put, back)
        };
        let cycle = |depth: f64, hz: f64| cycle_over(depth, hz, 0.4);
        let mut parts: Vec<String> = [0.01, 0.02]
            .iter()
            .map(|&d| {
                let (put, back) = cycle(d, 1000.0);
                let (put_s, back_s) = cycle(d, 360.0);
                format!(
                    "{:.0} mm: in {:.1} J, back {:.1} J, lost {:.1} J ({:.0} %), at 360 Hz lost {:.1} J",
                    d * 1e3,
                    put,
                    back,
                    put - back,
                    100.0 * (put - back) / put,
                    put_s - back_s
                )
            })
            .collect();
        if b.damping > 0.0 {
            // Rate dependence (APE-237): the same 20 mm squash at a kerb
            // strike's pace and four times faster (a hard landing).
            let lost = |period: f64| {
                let (put, back) = cycle_over(0.02, 1000.0, period);
                format!("{:.0} ms {:.1} J ({:.0} %)", period * 1e3, put - back, 100.0 * (put - back) / put)
            };
            parts.push(format!("damping {:.0} N s/m, 20 mm lost over {}, {}", b.damping, lost(0.4), lost(0.1)));
        }
        lines.push(format!("  {name} (hysteresis {:.2}): {}", b.hysteresis, parts.join("; ")));
    }
    if !lines.is_empty() {
        println!("bump-rubber loops (squash past the gap and release, 0.4 s, 1 kHz):");
        for l in lines {
            println!("{l}");
        }
    }
}

/// Camber, roll centre, steering axis and stop force against travel for one
/// axle (left wheel; both sides together in heave), then the roll centre
/// as the axle rolls.
fn curves(def: &CarDefinition, car: &Car, front: bool) {
    let p = &def.params;
    let (axle, track, l, r) =
        if front { (&p.front, p.geometry.track_front, FL, FR) } else { (&p.rear, p.geometry.track_rear, RL, RR) };
    let (kl, kr) = (car.corner_kinematics(l), car.corner_kinematics(r));
    let radius = if front { &def.front_tire } else { &def.rear_tire }.loaded_radius(def.static_load(front));
    let camber0 = axle.static_camber_deg.to_radians();
    let stop = |q: f64| axle.bump_stop.map_or(0.0, |b| b.force(q));
    // Anti geometry at each travel (the side-view force line's slope):
    // braking, and on power for a driven axle.
    let (cg, wb, bias) = (p.mass.cg_height, p.geometry.wheelbase, p.brakes.front_bias());
    let share = if front { bias } else { 1.0 - bias };
    let driven = p.layout().drives(usize::from(!front));
    let (anti_name, power_name) = if front { ("dive", "lift pwr") } else { ("lift", "squat") };
    println!(
        "        {:>6} {:>8} {:>9} {:>8} {:>7} {:>7} {:>6}{} {:>13}{} {:>6}",
        "travel",
        "camber",
        "gain",
        "RC above",
        "scrub",
        "toe-in",
        format!("anti-{anti_name}"),
        if driven { format!(" {:>9}", format!("anti-{power_name}")) } else { String::new() },
        "side-view IC",
        if front { "  caster    KPI  trail  scrub r" } else { "" },
        "stop"
    );
    println!(
        "        {:>6} {:>8} {:>9} {:>8} {:>7} {:>7} {:>6}{} {:>13}{} {:>6}",
        "mm",
        "deg",
        "deg/10mm",
        "ground mm",
        "mm",
        "deg",
        "%",
        if driven { format!(" {:>9}", "%") } else { String::new() },
        "x, h mm",
        if front { "     deg    deg     mm       mm" } else { "" },
        "N"
    );
    let droop = axle.droop_limit.unwrap_or(0.04);
    let travels = std::iter::once(-droop).chain([-0.02, -0.01, 0.0, 0.01, 0.02, 0.03, 0.04, 0.06].into_iter().filter(|&q| q > -droop + 1e-9));
    for q in travels {
        let (a, b) = (kl.pose(q), kr.pose(q));
        let rc = apex_vehicle::suspension::roll_centre(track, &a, &b).map_or(f64::NAN, |(_, z)| z - q);
        let steering = if front {
            let g = p.steering.kingpin().moved(true, camber0, radius, &a);
            format!(
                "  {:>6.2} {:>6.2} {:>6.1} {:>8.1}",
                g.caster.to_degrees(),
                g.kpi.to_degrees(),
                g.trail * 1e3,
                g.scrub * 1e3
            )
        } else {
            String::new()
        };
        // Side-view IC from the design contact patch, height above the
        // ground under the wheel (which is at the travel in the body).
        let ic = a.sv_instant_centre().map_or("-".to_string(), |(x, z)| format!("{:+.0}, {:.0}", x * 1e3, (z - q) * 1e3));
        let power = if driven {
            format!(" {:>9.1}", 100.0 * a.anti_squat(front, radius, cg, wb))
        } else {
            String::new()
        };
        println!(
            "        {:>+6.0} {:>+8.2} {:>+9.3} {:>8.1} {:>+7.1} {:>+7.3} {:>9.1}{power} {:>13}{steering} {:>6.0}{}",
            q * 1e3,
            (camber0 + a.camber).to_degrees(),
            a.camber_rate.to_degrees() * 0.01,
            rc * 1e3,
            a.contact.y * 1e3,
            -a.steer.to_degrees(),
            100.0 * a.anti_brake(front, share, cg, wb),
            ic,
            stop(q),
            if axle.droop_limit.is_some_and(|d| (q + d).abs() < 1e-9) { "  (droop limit)" } else { "" }
        );
    }
    // Roll: one side up, the other down by the same travel (a left turn
    // compresses the right). Roll centre relative to the ground plane
    // through the two contact patches, along it from the centreline.
    let rolled: Vec<String> = [0.01, 0.02, 0.03]
        .iter()
        .filter_map(|&q| {
            let (a, b) = (kl.pose(-q), kr.pose(q));
            let (y, z) = apex_vehicle::suspension::roll_centre(track, &a, &b)?;
            let tilt = (2.0 * q / track).atan(); // ground in the body frame
            let (s, c) = tilt.sin_cos();
            Some(format!("{:.0} mm: {:+.0} / {:.0}", q * 1e3, (y * c - z * s) * 1e3, (y * s + z * c) * 1e3))
        })
        .collect();
    println!("        roll (travel each side): roll centre across / above the ground, mm: {}", rolled.join(", "));
}

/// Bump stops and droop limits in use: full braking on flat ground, then
/// the left wheels on a kerb strip (Apex Park's profile: 30 mm up over
/// 0.25 m, 6 mm rumble ridges every 0.5 m, 12 m long) at 25 m/s, rolling
/// and under full braking. Each with the car file's suspension and with
/// the linear one (no linkage, stops or droop limits).
fn travel_limits(def: &CarDefinition) {
    let mut linear = def.clone();
    for axle in [&mut linear.params.front, &mut linear.params.rear] {
        axle.make_linear();
    }
    let gaps = [&def.params.front, &def.params.rear].map(|a| a.bump_stop.map_or(f64::NAN, |b| b.gap * 1e3));
    println!(
        "travel limits: bump rubbers at {:.0} / {:.0} mm (front / rear), droop limits {:.0} / {:.0} mm",
        gaps[0],
        gaps[1],
        def.params.front.droop_limit.map_or(f64::NAN, |d| d * 1e3),
        def.params.rear.droop_limit.map_or(f64::NAN, |d| d * 1e3)
    );
    println!(
        "  {:<44} {:>15} {:>15} {:>11} {:>11} {:>15} {:>9}",
        "", "FL travel mm", "RL travel mm", "on rubber", "rubber", "FL load peak N", "rack N m"
    );
    for (name, kerb, brake, speed) in [
        ("full braking from 30 m/s", false, true, 30.0),
        ("kerb strip, left wheels, 25 m/s", true, false, 25.0),
        ("kerb strip under full braking", true, true, 25.0),
    ] {
        for (label, d) in [("linear", &linear), ("car file", def)] {
            let s = kerb_run(d, kerb, brake, speed);
            println!(
                "  {:<44} {:>+6.1} .. {:>+5.1} {:>+6.1} .. {:>+5.1} {:>9.0}ms {:>9.0} N {:>15.0} {:>9}",
                format!("{name} ({label})"),
                s.fl.0 * 1e3,
                s.fl.1 * 1e3,
                s.rl.0 * 1e3,
                s.rl.1 * 1e3,
                s.rubber_time * 1e3,
                s.peak_stop,
                s.peak_load,
                if s.rack_range.is_nan() { "-".to_string() } else { format!("{:.2}", s.rack_range) },
            );
            if label == "car file" {
                let key = match (kerb, brake) {
                    (false, _) => "travel.braking_30",
                    (true, false) => "travel.kerb_25",
                    (true, true) => "travel.kerb_25_braking",
                };
                metric(format!("{key}.fl_bump"), "mm", s.fl.1 * 1e3);
                metric(format!("{key}.rl_bump"), "mm", s.rl.1 * 1e3);
                metric(format!("{key}.on_rubber"), "ms", s.rubber_time * 1e3);
                metric(format!("{key}.fl_load_peak"), "N", s.peak_load);
                if kerb {
                    metric(format!("{key}.rack_peak_to_peak"), "N m", s.rack_range);
                }
            }
        }
    }
    println!("  (on rubber: time any corner's bump rubber carries load; rack: peak-to-peak steering torque on the kerb)\n");
}

/// Left side of the road (y > 0.3 m) carries a kerb from x = 0 to 12 m.
#[derive(Debug)]
struct KerbStrip;

impl KerbStrip {
    fn height(x: f64, y: f64) -> f64 {
        if y < 0.3 || !(0.0..12.0).contains(&x) {
            return 0.0;
        }
        let ramp = (x / 0.25).min((12.0 - x) / 0.25).min(1.0);
        ramp * (0.03 + 0.006 * (std::f64::consts::TAU * x / 0.5).sin())
    }
}

impl apex_core::surface::Surface for KerbStrip {
    fn contact(&self, p: Vec3) -> apex_core::surface::SurfaceContact {
        let (h, z) = (1e-4, Self::height(p.x, p.y));
        let slope = (Self::height(p.x + h, p.y) - Self::height(p.x - h, p.y)) / (2.0 * h);
        apex_core::surface::SurfaceContact {
            point: Vec3::new(p.x, p.y, z),
            normal: Vec3::new(-slope, 0.0, 1.0).try_normalize().unwrap_or(Vec3::Z),
            properties: apex_core::surface::SurfaceProperties::ASPHALT,
        }
    }
}

struct KerbStats {
    fl: (f64, f64),
    rl: (f64, f64),
    rubber_time: f64,
    peak_stop: f64,
    peak_load: f64,
    rack_range: f64,
}

fn kerb_run(def: &CarDefinition, kerb: bool, brake: bool, speed: f64) -> KerbStats {
    let dt = FixedStep::from_rate_hz(PHYSICS_HZ, 1).dt();
    let mut car = Car::new(def.clone());
    if kerb {
        car.set_surface(std::sync::Arc::new(KerbStrip));
    }
    car.place(-20.0, 0.0, 0.0);
    for _ in 0..1500 {
        car.step(&Controls { clutch: Some(1.0), ..Default::default() }, dt);
    }
    car.set_speed(speed);
    let mut s = KerbStats { fl: (0.0, 0.0), rl: (0.0, 0.0), rubber_time: 0.0, peak_stop: 0.0, peak_load: 0.0, rack_range: 0.0 };
    let (mut rack_min, mut rack_max) = (f64::MAX, f64::MIN);
    let mut t = 0.0;
    // Kerb runs: from 2 m before the kerb to its end. Braking on flat
    // ground: 2.5 s from the start of the brakes; on the kerb from 8 m
    // before it (~20 m/s at the kerb).
    let brake_from = -2.0;
    while (kerb && car.position.x < 12.0) || (!kerb && t < 2.5) {
        let (throttle, _) = hold_speed(&car, speed);
        let braking = brake && (!kerb || car.position.x > -8.0);
        let c = Controls {
            throttle: if braking { 0.0 } else { throttle },
            brake: if braking { 1.0 } else { 0.0 },
            clutch: braking.then_some(1.0),
            ..Default::default()
        };
        let out = car.step(&c, dt);
        if car.body_velocity().x < 1.0 {
            break;
        }
        t += dt;
        if kerb && car.position.x < brake_from {
            continue;
        }
        let travel = |i: usize| out.corners[i].travel;
        s.fl = (s.fl.0.min(travel(FL)), s.fl.1.max(travel(FL)));
        s.rl = (s.rl.0.min(travel(RL)), s.rl.1.max(travel(RL)));
        let stops = out.corners.map(|c| c.stop_force);
        if stops.iter().any(|&f| f > 0.0) {
            s.rubber_time += dt;
        }
        s.peak_stop = stops.iter().fold(s.peak_stop, |m, &f| m.max(f));
        s.peak_load = s.peak_load.max(out.corners[FL].fz);
        if kerb {
            rack_min = rack_min.min(out.steering_torque);
            rack_max = rack_max.max(out.steering_torque);
        }
    }
    s.rack_range = if kerb { rack_max - rack_min } else { f64::NAN };
    s
}

fn skidpad(mut car: Car) -> Recorder {
    const SPEED: f64 = 20.0;
    let p = car.definition().params.clone();
    let sw = p.steering.steering_wheel_for(2.0_f64.to_radians());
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
    metric("skidpad.lateral", "g", ay / GRAVITY);
    metric("skidpad.roll_gradient", "deg/g", roll.to_degrees() / (ay / GRAVITY));
    metric("skidpad.load_transfer", "N", transfer);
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
    let static_camber = -p.front.static_camber_deg.to_radians();
    let travel_camber = static_camber + car.corner_kinematics(FR).pose(c[FR].travel).camber;
    let steer_camber = car.kingpin(FR).map_or(0.0, |k| k.steer(k.solve(c[FR].steer_angle).0).camber - travel_camber);
    let predicted = travel_camber + steer_camber - roll;
    println!(
        "  outer front: {:+.1} mm travel, camber {:+.2} deg ISO vs {:+.2} predicted (static {:+.2}, steering {:+.2})",
        c[FR].travel * 1e3,
        c[FR].camber.to_degrees(),
        predicted.to_degrees(),
        rest.corners[FR].camber.to_degrees(),
        steer_camber.to_degrees()
    );
    compliance_at(&p, c);
    steering_yield(&car, sw, c);
    rec
}

/// Compliance steer and camber (APE-237) of the outside wheels at the
/// tire forces in `c`, as the car applies them: toe-out (+) and camber,
/// top outward (+), against the lateral force pushing the tire inboard.
fn compliance_at(p: &CarParams, c: &[CornerOutput; 4]) {
    let mut parts = Vec::new();
    for (name, axle, i) in [("outer front", &p.front, FR), ("outer rear", &p.rear, RR)] {
        let Some(k) = axle.compliance else { continue };
        let f = &c[i].wheel.forces;
        let (steer, camber) = k.deflection(false, f.fx, f.fy);
        // Right wheel: toe-out turns it right (-), top outward is -y (-).
        parts.push(format!(
            "{name} {:+.3} deg toe-out, {:+.3} deg camber at {:.2} kN inboard",
            -steer.to_degrees(),
            -camber.to_degrees(),
            f.fy * 1e-3
        ));
    }
    if !parts.is_empty() {
        println!("  compliance: {}", parts.join("; "));
    }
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
    let (h, l, bias) = (p.mass.cg_height, p.geometry.wheelbase, p.brakes.front_bias());
    let front = p.front.geometry(p.geometry.track_front);
    let rear = p.rear.geometry(p.geometry.track_rear);

    // Braking, clutch in: engine braking would act through the half-shafts.
    let mut car = Car::new(def.clone());
    car.set_speed(25.0);
    let mut out = CarOutput::default();
    for _ in 0..1000 {
        out = car.step(&Controls { brake: 0.5, clutch: Some(1.0), ..Default::default() }, 1e-3);
    }
    // The geometry at ride height, and at the travel the car runs at.
    let at = |c: usize| car.corner_kinematics(c).pose(out.corners[c].travel);
    println!(
        "braking {:.2} g: anti-dive {:.0}% (geometry {:.0}%, {:.0}% at its travel), anti-lift {:.0}% (geometry {:.0}%, {:.0}% at its travel); travel front {:+.1} mm, rear {:+.1} mm",
        -out.acceleration.x / GRAVITY,
        100.0 * share(&out, FL, FR),
        100.0 * front.anti_brake(bias, h, l),
        100.0 * at(FL).anti_brake(true, bias, h, l),
        100.0 * share(&out, RL, RR),
        100.0 * rear.anti_brake(1.0 - bias, h, l),
        100.0 * at(RL).anti_brake(false, 1.0 - bias, h, l),
        out.corners[FL].travel * 1e3,
        out.corners[RL].travel * 1e3
    );

    let mut car = Car::new(def.clone());
    for _ in 0..1500 {
        out = car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
    }
    // Each driven axle's links carry its share of the drive's transfer
    // (the geometry figure is for an axle taking all the drive).
    let [tf, tr] = out.drivetrain.axle_torques;
    let mut parts = Vec::new();
    let mut travel = Vec::new();
    if p.layout().drives(1) {
        let radius = def.rear_tire.loaded_radius(rest.corners[RL].fz);
        let at = car.corner_kinematics(RL).pose(out.corners[RL].travel).anti_squat(false, radius, h, l);
        parts.push(format!(
            "anti-squat {:.0}% (geometry {:.0}%, {:.0}% at its travel)",
            100.0 * share(&out, RL, RR),
            100.0 * rear.anti_squat(radius, h, l) * (tr / (tf + tr)),
            100.0 * at * (tr / (tf + tr))
        ));
        travel.push(format!("rear {:+.1} mm", out.corners[RL].travel * 1e3));
    }
    if p.layout().drives(0) {
        let radius = def.front_tire.loaded_radius(rest.corners[FL].fz);
        let at = car.corner_kinematics(FL).pose(out.corners[FL].travel).anti_squat(true, radius, h, l);
        parts.push(format!(
            "anti-lift on power {:.0}% (geometry {:.0}%, {:.0}% at its travel)",
            100.0 * share(&out, FL, FR),
            100.0 * front.anti_squat(radius, h, l) * (tf / (tf + tr)),
            100.0 * at * (tf / (tf + tr))
        ));
        travel.push(format!("front {:+.1} mm", out.corners[FL].travel * 1e3));
    }
    println!("accelerating {:.2} g: {}; travel {}", out.acceleration.x / GRAVITY, parts.join(", "), travel.join(", "));
    println!("  (geometry: the textbook figure, which leaves out the unsprung masses' own inertia)\n");
}

/// Tip-in from steady part throttle in `gear` at `speed`: the shaft torque
/// rings at the shunt frequency. Returns the shaft-torque trace after the
/// step and the dt.
fn tip_in(def: &CarDefinition, gear: i32, speed: f64) -> (Vec<f64>, Vec<f64>, f64) {
    let dt = FixedStep::from_rate_hz(PHYSICS_HZ, 1).dt();
    let mut car = Car::new(mean_torque(def));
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

/// `def` with the engine giving its mean torque only (`firing_pulses`
/// off): for the driveline's own response, which the firing pulses
/// (APE-245) would ripple at the firing frequency.
fn mean_torque(def: &CarDefinition) -> CarDefinition {
    let mut v = def.clone();
    if let Some(c) = &mut v.params.engine.compression {
        c.firing_pulses = false;
    }
    v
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
    let diffs = match (p.layout(), &p.centre_diff) {
        (DriveLayout::All, Some(c)) => format!(
            "all-wheel drive: centre {:.0}% front (front ratio {:.4}){}{}{}, front {}, rear {}",
            c.front_share * 100.0,
            c.front_ratio,
            if c.locked { ", locked" } else { "" },
            if c.preload > 0.0 || c.power_ramp > 0.0 { format!(", clutch {:.0} N m + {:.2}/{:.2} |Tin|", c.preload, c.power_ramp, c.coast_ramp) } else { String::new() },
            if c.viscous > 0.0 { format!(", viscous {:.0} N m s/rad", c.viscous) } else { String::new() },
            if p.front_lsd.is_some() { "LSD" } else { "open" },
            if p.lsd.is_some() { "LSD" } else { "open" },
        ),
        (DriveLayout::Front, _) => format!("front drive, {}", if p.lsd.is_some() { "LSD" } else { "open diff" }),
        _ => (if p.lsd.is_some() { "LSD" } else { "open diff" }).to_string(),
    };
    let shafts = match (d.stiffness, d.shaft_lengths) {
        (PerShaft::Both(k), None) => format!("k {k:.0} N m/rad"),
        _ => {
            let k = p.shaft_stiffness();
            let x = if p.layout() == DriveLayout::Front { 0 } else { 2 };
            format!("k {:.0} / {:.0} N m/rad left / right ({:.0} in series)", k[x], k[x + 1], p.common_stiffness())
        }
    };
    let spiders = if d.spider_inertia > 0.0 { format!(", spider gears {:.4} kg m^2", d.spider_inertia) } else { String::new() };
    println!("
driveline: {shafts}{spiders}, efficiency {:.0}%, {diffs}", d.efficiency * 100.0);
    let driven = layout_name(p.layout());
    let mut rec = Recorder::new(vec![
        Channel::new("time", "s"),
        Channel::new("shaft_torque", "N m"),
        Channel::new("long_accel", "g"),
    ]);
    // The FF1600's test speeds where they put the car in that gear; else
    // 4000 rpm in it (`set_speed` takes the highest gear at 3500 rpm or more).
    let speed_in = |gear: i32, ff: f64| {
        let mut car = Car::new(def.clone());
        car.set_speed(ff);
        if car.drivetrain().gear() == gear {
            return ff;
        }
        let front = p.layout() == DriveLayout::Front;
        let r = if front { &def.front_tire } else { &def.rear_tire }.loaded_radius(def.static_load(front));
        4000.0 * std::f64::consts::TAU / 60.0 / p.overall_ratio(gear) * r
    };
    for (gear, ff) in [(2, 17.0), (3, 24.0)] {
        let speed = speed_in(gear, ff);
        let (shaft, accel, h) = tip_in(def, gear, speed);
        let skip = (0.1 / h) as usize;
        let (f, overshoot, settle) = ringing(&shaft[skip..], h);
        let (_, accel_overshoot, _) = ringing(&accel[skip..], h);
        let g = p.overall_ratio(gear);
        // Both axles' springs on all-wheel drive (APE-249).
        let held = (p.shunt_stiffness() / ((p.engine.inertia + p.gearbox.input_inertia) * g * g + d.inertia)).sqrt() / std::f64::consts::TAU;
        metric(format!("driveline.tip_in_gear_{gear}.shunt"), "Hz", f);
        metric(format!("driveline.tip_in_gear_{gear}.shaft_overshoot"), "%", overshoot * 100.0);
        metric(format!("driveline.tip_in_gear_{gear}.settle"), "s", settle);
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
            peak_kappa = peak_kappa.max(driven_slip(def, &out));
            min_rpm = min_rpm.min(out.drivetrain.rpm);
        }
        if car.body_velocity().x >= 50.0 / 3.6 {
            t50 = released.map(|t0| t - t0);
        }
        t += dt;
    }
    println!(
        "  clutch-pedal start at 4000 rpm: 0-50 km/h {}, rpm dips to {min_rpm:.0}, peak {driven} slip ratio {peak_kappa:.2}",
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
            peak_kappa = peak_kappa.max(driven_slip(def, &out));
        }
        t += dt;
        if (t - 2.0).abs() < dt / 2.0 {
            kmh_1s = car.body_velocity().x * 3.6;
        }
    }
    println!("  clutch dump at 6500 rpm: peak {driven} slip ratio {peak_kappa:.1}, {kmh_1s:.0} km/h after 1 s");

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
    shifts_and_restart(def, dt);
    sequential_shifts(def, dt);
    dog_limits(def, dt);
    cranking(def, dt);
    firing(def, dt);
    unequal_shafts(def, dt);
    rec
}

/// Peak |shaft torque| [N m] and the most extreme slip ratio of the driven
/// axles' left wheels over `seconds` of steps from `step`.
fn shock(car: &mut Car, seconds: f64, dt: f64, mut step: impl FnMut(&mut Car, f64) -> CarOutput) -> (f64, f64) {
    let (mut peak, mut kappa): (f64, f64) = (0.0, 0.0);
    let mut t = 0.0;
    let left = driven_left(car.definition());
    while t < seconds {
        let out = step(car, t);
        peak = peak.max(out.drivetrain.shaft_torque.abs());
        for &i in &left {
            let k = out.corners[i].wheel.slip_ratio;
            if k.abs() > kappa.abs() {
                kappa = k;
            }
        }
        t += dt;
    }
    (peak, kappa)
}

/// Gear changes through the dogs (input-shaft inertia) and a stall restart.
fn shifts_and_restart(def: &CarDefinition, dt: f64) {
    let driven = layout_name(def.params.layout());
    // Sequential upshifts at full throttle from a standing start at 6300 rpm
    // (the robot's shift point), auto clutch: shaft torque just before vs
    // the 0.3 s after.
    let mut car = Car::new(def.clone());
    let mut before = 0.0;
    for gear in [1, 2] {
        while car.drivetrain().rpm() < 6300.0 || car.drivetrain().gear() != gear {
            before = car.step(&Controls { throttle: 1.0, ..Default::default() }, dt).drivetrain.shaft_torque;
        }
        car.shift_up();
        let (peak, kappa) = shock(&mut car, 0.3, dt, |c, _| c.step(&Controls { throttle: 1.0, ..Default::default() }, dt));
        println!(
            "  upshift {gear}->{} at 6300 rpm, full throttle: shaft torque {before:.0} N m before, peak {peak:.0} N m after, {driven} slip ratio {kappa:+.3}",
            gear + 1
        );
    }

    // H-pattern 3 -> 2 at 90 km/h on the overrun, clutch floored, no blip,
    // pedal back out over 0.3 s.
    let mut car = Car::new(def.clone());
    car.set_speed(25.0);
    car.set_lever(Some(3));
    for _ in 0..200 {
        car.step(&Controls { clutch: Some(0.0), ..Default::default() }, dt);
    }
    let rpm = car.drivetrain().rpm();
    let (steady, _) = shock(&mut car, 0.1, dt, |c, _| c.step(&Controls { clutch: Some(0.0), ..Default::default() }, dt));
    for _ in 0..50 {
        car.step(&Controls { clutch: Some(1.0), ..Default::default() }, dt);
    }
    car.set_lever(Some(2));
    // The dogs going in (clutch still floored), then the clutch taking up.
    let (dogs, _) = shock(&mut car, 0.1, dt, |c, _| c.step(&Controls { clutch: Some(1.0), ..Default::default() }, dt));
    let (peak, kappa) = shock(&mut car, 0.5, dt, |c, t| {
        let pedal = (1.0 - t / 0.3).clamp(0.0, 1.0);
        c.step(&Controls { clutch: Some(pedal), ..Default::default() }, dt)
    });
    println!(
        "  H-pattern 3->2 at 90 km/h ({rpm:.0} rpm), clutch floored, no blip: shaft torque {steady:.0} N m before, peak {dogs:.0} N m as the dogs go in, {peak:.0} N m as the clutch takes up, {driven} slip ratio {kappa:+.3}"
    );

    // Stall at rest in first (pedal let straight out), then the clutch
    // pressed: time until the engine idles again (auto-start).
    let mut car = Car::new(def.clone());
    car.set_lever(Some(1));
    for _ in 0..2000 {
        car.step(&Controls { clutch: Some(0.0), ..Default::default() }, dt);
    }
    let stalled = car.step(&Controls { clutch: Some(0.0), ..Default::default() }, dt).drivetrain.stalled;
    let idle = def.params.engine.idle_rpm;
    let mut t = 0.0;
    while t < 3.0 && (car.drivetrain().rpm() < 0.96 * idle) {
        car.step(&Controls { clutch: Some(1.0), ..Default::default() }, dt);
        t += dt;
    }
    println!("  stalled in first ({stalled}), clutch pressed: idling ({:.0} rpm) after {:.2} s", car.drivetrain().rpm(), t);
}

/// Sequential shifts (APE-230), auto clutch as the robot drives: upshifts
/// at full throttle 300 rpm short of the limiter from a standing start,
/// then downshifts on the overrun (blipped) from the top gear at 85 % of
/// the limiter. Per shift: the dogs' impact energy, how long until the gear
/// is in and until the clutch is locked again (slip under 50 rpm), and the
/// peak shaft torque over the 0.3 s after the request.
fn sequential_shifts(def: &CarDefinition, dt: f64) {
    let p = def.params.drivetrain();
    let n = p.forward_gears();
    let limit = p.engine.rev_limit_rpm;
    // Track one shift from its request: (energy, in, locked, peak, ratchets).
    let follow = |car: &mut Car, throttle: f64| {
        let (mut energy, mut t_in, mut t_lock, mut peak, mut ratchets): (f64, Option<f64>, Option<f64>, f64, u32) =
            (0.0, None, None, 0.0, 0);
        let mut t = 0.0;
        while t < 0.3 {
            let d = car.step(&Controls { throttle, ..Default::default() }, dt).drivetrain;
            t += dt;
            energy = energy.max(d.dog_energy);
            ratchets += u32::from(d.dog_ratchet);
            peak = peak.max(d.shaft_torque.abs());
            if t_in.is_none() && d.gear != NEUTRAL {
                t_in = Some(t);
            }
            if t_in.is_some() && d.clutch_slip_rpm.abs() < 50.0 {
                t_lock.get_or_insert(t);
            } else {
                t_lock = None;
            }
        }
        let ms = |t: Option<f64>| t.map_or("-".to_string(), |t| format!("{:.0} ms", t * 1e3));
        let rat = if ratchets > 0 { format!(", {ratchets} ratchets") } else { String::new() };
        format!("{energy:.0} J, in {}, locked {}, peak {peak:.0} N m{rat}", ms(t_in), ms(t_lock))
    };
    let mut car = Car::new(def.clone());
    let mut lines = Vec::new();
    for gear in 1..n {
        let mut t = 0.0;
        while (car.drivetrain().rpm() < limit - 300.0 || car.drivetrain().gear() != gear) && t < 30.0 {
            car.step(&Controls { throttle: 1.0, ..Default::default() }, dt);
            t += dt;
        }
        car.shift_up();
        lines.push(format!("{gear}->{}: {}", gear + 1, follow(&mut car, 1.0)));
    }
    println!("  sequential upshifts, full throttle at {:.0} rpm: {}", limit - 300.0, lines.join("; "));
    // Downshifts: each from its own steady speed on the overrun, where the
    // lower gear lands at 85 % of the limiter.
    let front = p.layout() == DriveLayout::Front;
    let radius = if front { &def.front_tire } else { &def.rear_tire }.loaded_radius(def.static_load(front));
    let mut lines = Vec::new();
    for gear in (2..=n).rev() {
        let mut car = Car::new(def.clone());
        let v = 0.85 * limit * std::f64::consts::TAU / 60.0 * radius / p.overall_ratio(gear - 1);
        car.set_speed(v);
        car.set_lever(Some(gear));
        for _ in 0..300 {
            car.step(&Controls::default(), dt);
        }
        car.set_lever(None);
        for _ in 0..200 {
            car.step(&Controls::default(), dt);
        }
        let rpm = car.drivetrain().rpm();
        car.shift_down();
        lines.push(format!("{gear}->{} at {:.0} km/h ({rpm:.0} rpm): {}", gear - 1, v * 3.6, follow(&mut car, 0.0)));
    }
    println!("  sequential downshifts, overrun: {}", lines.join("; "));
}

/// The dog faces' limit (APE-75): H-pattern downshifts with the clutch
/// floored and no blip, the energy each engagement's impact takes, and
/// whether it went in or bounced out; then a clutchless one with the revs
/// matched.
fn dog_limits(def: &CarDefinition, dt: f64) {
    let Some(limit) = def.params.gearbox.dog_bounce_energy else {
        println!("  dogs: no gearbox.dog_bounce_energy, every engagement goes in");
        return;
    };
    let shift = |kmh: f64, from: i32, to: i32| {
        let mut car = Car::new(def.clone());
        car.set_speed(kmh / 3.6);
        car.set_lever(Some(from));
        let pedal = |car: &mut Car, pedal: f64, steps: usize| {
            for _ in 0..steps {
                car.step(&Controls { clutch: Some(pedal), ..Default::default() }, dt);
            }
        };
        pedal(&mut car, 1.0, 50);
        pedal(&mut car, 0.0, 300);
        pedal(&mut car, 1.0, 50);
        let rpm = car.drivetrain().rpm();
        car.set_lever(Some(to));
        let d = car.step(&Controls { clutch: Some(1.0), ..Default::default() }, dt).drivetrain;
        let went = if d.dog_bounce { "bounces out" } else { "in" };
        format!("{from}->{to} at {kmh:.0} km/h ({rpm:.0} rpm) {:.0} J {went}", d.dog_energy)
    };
    let mut lines = vec![shift(90.0, 3, 2), shift(90.0, 3, 1)];
    let top = def.params.drivetrain().forward_gears().min(4);
    for to in (1..top).rev() {
        lines.push(shift(150.0, top, to));
    }
    println!("  dogs (faces take {limit:.0} J), clutch floored, no blip: {}", lines.join("; "));

    // Clutchless: 3 -> 2 at 90 km/h, pedal up, lever through neutral with
    // a blip to second's revs.
    let mut car = Car::new(def.clone());
    car.set_speed(25.0);
    car.set_lever(Some(3));
    for _ in 0..300 {
        car.step(&Controls { clutch: Some(0.0), ..Default::default() }, dt);
    }
    car.set_lever(Some(NEUTRAL));
    let p = def.params.drivetrain();
    let front = p.layout() == DriveLayout::Front;
    let radius = if front { &def.front_tire } else { &def.rear_tire }.loaded_radius(def.static_load(front));
    let target = p.overall_ratio(2) * car.body_velocity().x / radius * 60.0 / std::f64::consts::TAU;
    let mut t = 0.0;
    while car.drivetrain().rpm() < target - 150.0 && t < 1.0 {
        car.step(&Controls { throttle: 1.0, clutch: Some(0.0), ..Default::default() }, dt);
        t += dt;
    }
    car.set_lever(Some(2));
    let d = car.step(&Controls { clutch: Some(0.0), ..Default::default() }, dt).drivetrain;
    println!(
        "  clutchless 3->2 at 90 km/h, blipped to {:.0} rpm (second wants {target:.0}): gear {}, {:.2} J, {:+.3} N m s",
        d.rpm, d.gear, d.dog_energy, d.dog_impulse
    );
}

/// Cranking (APE-75): the dead engine on the starter, clutch pressed, the
/// tank dry so it cannot fire: how far the speed swings with the
/// compressions. Then with fuel: when a cylinder catches, and idle.
fn cranking(def: &CarDefinition, dt: f64) {
    let Some(warm) = crank_at(def, None, dt) else {
        println!("  cranking: the car carries no fuel tank to run dry");
        return;
    };
    let pulses = if def.params.engine.compression.is_some() { "" } else { " (no [engine.compression])" };
    println!("  cranking{pulses}, clutch pressed, no fuel: {}", warm.line());
    // Cold starts (APE-244): the oil's viscosity raises the friction.
    let oil = &def.params.engine.oil;
    println!("  cold starts, oil and coolant at (friction x warm): cranking with no fuel; with fuel");
    for c in [40.0, 20.0, 10.0, 0.0, -10.0, -20.0, -30.0] {
        let t = c + 273.15;
        if let Some(r) = crank_at(def, Some(t), dt) {
            println!("    {c:+4.0} degC (x{:.2}, oil {:.0} mm^2/s): {}", oil.friction_factor(t), oil.viscosity(t), r.line());
        }
    }
    engine_heat(def);
}

/// Warm-up and cool-down (APE-259), on the drivetrain alone in neutral in
/// 20 degC air: idling from 20 degC to the thermostat, and switched off
/// warm, the oil and coolant after 1, 2 and 4 hours.
fn engine_heat(def: &CarDefinition) {
    let p = def.params.drivetrain();
    let (air, warm) = (20.0 + ZERO_CELSIUS, p.engine.oil.warm);
    let mut d = Drivetrain::new(p.clone());
    d.set_lever(Some(NEUTRAL));
    d.set_ambient_temperature(air);
    d.set_oil_temperature(air);
    let h = 1e-3;
    let (mut t, mut rpm_cold) = (0.0, None);
    while d.oil_temperature() < warm && t < 7200.0 {
        let out = d.step(0.0, None, [0.0; 4], [0.0; 4], [1.0; 4], h);
        t += h;
        if t >= 10.0 && rpm_cold.is_none() {
            rpm_cold = Some(out.mean_rpm);
        }
    }
    let idle = (0..1000).map(|_| d.step(0.0, None, [0.0; 4], [0.0; 4], [1.0; 4], h).mean_rpm).sum::<f64>() / 1000.0;
    println!(
        "  warm-up idling in neutral from 20 degC air: {:.1} min to the thermostat ({:.0} degC), fast idle {:.0} rpm at first, {idle:.0} warm",
        t / 60.0,
        warm - ZERO_CELSIUS,
        rpm_cold.unwrap_or(f64::NAN)
    );
    // Switched off warm: dead and still, cooling in 20 degC air.
    d.set_auto_start(false);
    d.stop_engine();
    let (h, mut t, mut text) = (0.01, 0.0, Vec::new());
    for hours in [1.0, 2.0, 4.0] {
        while t < hours * 3600.0 {
            d.step(0.0, None, [0.0; 4], [0.0; 4], [1.0; 4], h);
            t += h;
        }
        text.push(format!("{:.0} degC after {hours:.0} h", d.oil_temperature() - ZERO_CELSIUS));
    }
    println!("  switched off warm in 20 degC air: {}", text.join(", "));
}

/// One crank test's results ([`crank_at`]).
struct Crank {
    /// Cranking speed, no fuel: lowest, highest, mean [rpm].
    speed: (f64, f64, f64),
    /// With fuel: when it fired and at what speed [s, rpm]; when it settled
    /// at its (fast) idle and at what speed [s, rpm].
    fired: Option<(f64, f64)>,
    idling: Option<(f64, f64)>,
}

impl Crank {
    fn line(&self) -> String {
        let (lo, hi, mean) = self.speed;
        let fired = self.fired.map_or("never fires".to_string(), |(t, rpm)| format!("fires after {t:.3} s at {rpm:.0} rpm"));
        let idling = self.idling.map_or("never idles".to_string(), |(t, rpm)| format!("idles steadily after {t:.2} s at {rpm:.0} rpm"));
        format!("{lo:.0}-{hi:.0} rpm, mean {mean:.0}; with fuel it {fired}, {idling}")
    }
}

/// Crank the engine in neutral with the clutch pressed, the oil and
/// coolant at `oil` [K] (None: warm): 2 s with the tank dry (the speed
/// after the first second), then with fuel and the starter held until it
/// fires (3 s at most), and how long until it idles steadily: running
/// above half its warm idle with the ECU's mean speed staying within 2 %
/// for 1 s (8 s at most; the proportional governor droops below a cold
/// fast idle's target). None if the car has no tank to run dry.
fn crank_at(def: &CarDefinition, oil: Option<f64>, dt: f64) -> Option<Crank> {
    let mut car = Car::new(def.clone());
    car.set_auto_start(false);
    car.set_lever(Some(NEUTRAL));
    car.set_fuel(Some(0.0)).ok()?;
    let pressed = Controls { clutch: Some(1.0), ..Default::default() };
    for _ in 0..(3.0 / dt) as usize {
        car.step(&pressed, dt);
    }
    if let Some(t) = oil {
        car.set_engine_temperature(t);
    }
    car.set_starter(true);
    let (mut lo, mut hi, mut sum, mut n) = (f64::MAX, f64::MIN, 0.0, 0.0);
    for i in 0..(2.0 / dt) as usize {
        let rpm = car.step(&pressed, dt).drivetrain.rpm;
        if i as f64 * dt >= 1.0 {
            (lo, hi, sum, n) = (lo.min(rpm), hi.max(rpm), sum + rpm, n + 1.0);
        }
    }
    // Stopped again, then fuel and the starter held until it runs.
    car.set_starter(false);
    for _ in 0..(3.0 / dt) as usize {
        car.step(&pressed, dt);
    }
    car.set_fuel(Some(5.0)).expect("the tank takes 5 kg");
    let e = &def.params.engine;
    let (mut t, mut fired, mut idling) = (0.0, None, None);
    let mut settled: Option<(f64, f64)> = None;
    car.set_starter(true);
    while t < 8.0 && idling.is_none() {
        let d = car.step(&pressed, dt).drivetrain;
        t += dt;
        if fired.is_none() && !d.stalled {
            fired = Some((t, d.rpm));
            car.set_starter(false);
        }
        if fired.is_none() && t >= 3.0 {
            break;
        }
        match settled {
            Some((since, rpm)) if !d.stalled && (d.mean_rpm / rpm - 1.0).abs() < 0.02 => {
                if t - since >= 1.0 {
                    idling = Some((since, d.mean_rpm));
                }
            }
            _ => settled = (fired.is_some() && !d.stalled && d.mean_rpm > 0.5 * e.idle_rpm).then_some((t, d.mean_rpm)),
        }
    }
    Some(Crank { speed: (lo, hi, sum / n), fired, idling })
}

/// Firing pulses (APE-230): idling in neutral, the engine speed's swing;
/// then full throttle in fourth (or the top gear) through 4500 rpm (H-pattern, no pedal), the
/// gas torque about the mean, the peak combustion pressure and the shaft
/// torque's ripple, against the same with `firing_pulses` off (the mean).
/// The pulses are switched on here whatever the car file says.
fn firing(def: &CarDefinition, dt: f64) {
    let Some(c) = def.params.engine.compression.clone() else {
        println!("  firing pulses: no [engine.compression]");
        return;
    };
    let run = |def: &CarDefinition| {
        let mut car = Car::new(def.clone());
        car.set_lever(Some(NEUTRAL));
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        let (mut ecu_lo, mut ecu_hi) = (f64::MAX, f64::MIN);
        for i in 0..(2.0 / dt) as usize {
            let d = car.step(&Controls::default(), dt).drivetrain;
            if i as f64 * dt >= 1.0 {
                (lo, hi) = (lo.min(d.rpm), hi.max(d.rpm));
                (ecu_lo, ecu_hi) = (ecu_lo.min(d.mean_rpm), ecu_hi.max(d.mean_rpm));
            }
        }
        // The top gear (fourth at most) at full throttle from 3000 rpm,
        // measured over 4400-4600 rpm.
        let p = def.params.drivetrain();
        let top = p.forward_gears().min(4);
        let front = p.layout() == DriveLayout::Front;
        let radius = if front { &def.front_tire } else { &def.rear_tire }.loaded_radius(def.static_load(front));
        let mut car = Car::new(def.clone());
        car.set_speed(3000.0 * std::f64::consts::TAU / 60.0 * radius / p.overall_ratio(top));
        car.set_lever(Some(top));
        let (mut gas, mut shaft, mut sum, mut n, mut indicated) = ([f64::MAX, f64::MIN], [f64::MAX, f64::MIN], 0.0, 0.0_f64, 0.0_f64);
        let mut t = 0.0;
        while car.drivetrain().rpm() < 4600.0 && t < 20.0 {
            let d = car.step(&Controls { throttle: 1.0, ..Default::default() }, dt).drivetrain;
            t += dt;
            if d.rpm >= 4400.0 {
                gas = [gas[0].min(d.firing_torque), gas[1].max(d.firing_torque)];
                shaft = [shaft[0].min(d.shaft_torque), shaft[1].max(d.shaft_torque)];
                (sum, n) = (sum + d.shaft_torque, n + 1.0);
                indicated = indicated.max(d.indicated_power / (d.rpm * std::f64::consts::TAU / 60.0));
            }
        }
        (lo, hi, gas, shaft, sum / n.max(1.0), indicated, (ecu_lo, ecu_hi))
    };
    let with = |on: bool| {
        let mut v = def.clone();
        if let Some(c) = &mut v.params.engine.compression {
            c.firing_pulses = on;
        }
        v
    };
    let (lo, hi, gas, shaft, mean, indicated, ecu) = run(&with(true));
    let (lo0, hi0, _, shaft0, mean0, _, _) = run(&with(false));
    let state = if c.firing_pulses { "on" } else { "off in the car file, on here" };
    // Peak cylinder pressure at full throttle: at 4500 rpm (as measured
    // above) and at the torque curve's peak, with its boost.
    let p = def.params.drivetrain();
    let curve = &def.params.engine.torque_curve;
    let peak = curve.iter().fold([0.0, 0.0], |b, q| if q[1] > b[1] { *q } else { b });
    let (at, at_deg) = c.firing_pressure(indicated, c.intake(1.0, p.full_throttle_torque(4500.0) / peak[1]));
    let (top, top_deg) = c.firing_pressure(peak[1] + p.friction_torque(peak[0]), c.intake(1.0, 1.0));
    println!(
        "  firing pulses ({state}): idling in neutral {lo:.0}-{hi:.0} rpm, the ECU's mean {:.0}-{:.0} (mean torque only {lo0:.0}-{hi0:.0}); full throttle in fourth at 4400-4600 rpm: gas torque {:+.0}..{:+.0} N m about the mean, shaft torque {:.0}-{:.0} N m (mean {mean:.0}; mean torque only {:.0}-{:.0}, mean {mean0:.0})",
        ecu.0,
        ecu.1,
        gas[0],
        gas[1],
        shaft[0],
        shaft[1],
        shaft0[0],
        shaft0[1],
    );
    println!(
        "    peak cylinder pressure, full throttle: {:.0} bar at {:.0} deg after TDC at 4500 rpm; {:.0} bar at {:.0} deg at peak torque ({:.0} rpm, intake {:.2} bar)",
        at / 1e5,
        at_deg.to_degrees(),
        top / 1e5,
        top_deg.to_degrees(),
        peak[0],
        c.intake(1.0, 1.0) / 1e5,
    );
    // Shaft torque ripple (max - min within +-100 rpm) by gear and speed:
    // full throttle, clutch pedal up, from 350 rpm below each mark, pulses
    // on against off.
    let ripple = |def: &CarDefinition, gear: i32| {
        let front = p.layout() == DriveLayout::Front;
        let radius = if front { &def.front_tire } else { &def.rear_tire }.loaded_radius(def.static_load(front));
        // (From above 3500 rpm, so `set_speed` puts it in this gear.)
        [4000.0, 5000.0, 6000.0].map(|mark| {
            let mut car = Car::new(def.clone());
            car.set_speed((mark - 350.0) * std::f64::consts::TAU / 60.0 * radius / p.overall_ratio(gear));
            car.set_lever(Some(gear));
            let [mut a, mut b] = [f64::MAX, f64::MIN];
            let mut t = 0.0;
            while car.drivetrain().mean_rpm() < mark + 100.0 && t < 10.0 {
                let d = car.step(&Controls { throttle: 1.0, clutch: Some(0.0), ..Default::default() }, dt).drivetrain;
                t += dt;
                if (d.mean_rpm - mark).abs() < 100.0 {
                    (a, b) = (a.min(d.shaft_torque), b.max(d.shaft_torque));
                }
            }
            if b >= a { b - a } else { f64::NAN }
        })
    };
    let rows: Vec<String> = (2..=p.forward_gears().min(4))
        .map(|g| {
            let (on, off) = (ripple(&with(true), g), ripple(&with(false), g));
            format!("{g}: {:.0}/{:.0}/{:.0} (off {:.0}/{:.0}/{:.0})", on[0], on[1], on[2], off[0], off[1], off[2])
        })
        .collect();
    println!("    shaft torque ripple, full throttle at 4000/5000/6000 rpm, N m peak to peak, by gear: {}", rows.join("; "));
}

/// The fuel in its tank (APE-220), with a `[fuel.tank]` box: how its
/// centre of mass sinks as it empties, the first sloshing mode's frequency
/// across and fore-aft at a few levels, the steady lateral and braking g at
/// which the pickup sucks air, and a steady circle on a low tank: when the
/// engine cuts.
fn fuel_tank(def: &CarDefinition, dt: f64) {
    let Some((f, t)) = def.params.fuel.and_then(|f| Some((f, f.tank?))) else {
        println!("\nfuel tank: none as a box ([fuel.tank]): no slosh or pickup");
        return;
    };
    println!("\nfuel tank (APE-220): {:.2} x {:.2} x {:.2} m, {} l, slosh damping {:.2} of critical", t.length, t.width, t.depth, f.capacity_l, t.slosh_damping);
    println!("  litres  level   fuel CG    car CG   slosh across / fore-aft   starves at: cornering  braking");
    let levels = [f.capacity_l, 40.0, 30.0, 20.0, 15.0, 10.0, 5.0, 2.0, 1.0, 0.5];
    for litres in levels.into_iter().filter(|l| *l <= f.capacity_l && (*l == f.capacity_l || *l < 0.9 * f.capacity_l)) {
        let kg = litres * f.density_kg_per_l;
        let h = t.level(litres);
        let fuel_z = def.params.fuel_position_at(kg).map_or(0.0, |r| r.z) + def.params.mass.cg_height;
        let car_z = def.params.mass_properties(kg).cg.z + def.params.mass.cg_height;
        let hz = |l: f64| TankParams::slosh_omega(l, h, GRAVITY) / std::f64::consts::TAU;
        let g = |lateral: bool| t.starvation_g(litres, lateral).map_or("never".to_string(), |g| format!("{g:.2} g"));
        println!(
            "  {litres:6.1}  {:4.0} mm  {:4.0} mm  {:6.1} mm   {:.2} Hz / {:.2} Hz          {:>9}  {:>7}",
            h * 1e3,
            fuel_z * 1e3,
            car_z * 1e3,
            hz(t.width),
            hz(t.length),
            g(true),
            g(false)
        );
    }
    println!("  collector {:.2} l, refilled at {:.2} l/s once covered", t.collector_l, t.refill_l_per_s);
    // A steady circle at 16 m/s (~40 m radius) on a low tank: the fuel
    // piled to the outside, when the engine first cuts.
    for litres in [0.5, 1.0, 2.0, 5.0] {
        let mut car = Car::new(def.clone());
        car.set_fuel(Some(litres * f.density_kg_per_l)).expect("a tank");
        car.set_speed(16.0);
        let (mut cut, mut g) = (None, 0.0);
        for i in 0..(30.0 / dt) as usize {
            let (throttle, brake) = hold_speed(&car, 16.0);
            let out = car.step(&Controls { steering_wheel_angle: 1.4, throttle, brake, ..Default::default() }, dt);
            if i as f64 * dt > 2.0 && cut.is_none() {
                g = out.acceleration.y / GRAVITY;
            }
            if out.fuel_tank.starved && cut.is_none() {
                cut = Some(i as f64 * dt);
            }
        }
        let cut = cut.map_or("runs on for 30 s".to_string(), |t| format!("cuts after {t:.1} s"));
        println!("  circle at 16 m/s, {g:.2} g, {litres} l aboard: {cut}");
    }
}

/// Unequal half-shafts (APE-75), built in code: the driven axles' shafts
/// 0.40 m left and 0.70 m right (a transverse engine's), the car's total
/// stiffness. Tip-in in second: the shunt, each wheel's torque at the
/// first peak and settled, and the shafts' twists; with an open
/// differential, then a limited-slip one (the car's, or 40 N m + 0.3 /
/// 0.2). Open, the wheels get equal torques and the long shaft
/// winds up further; held, the stiff shaft takes more of a sudden change
/// until its tire has slipped the difference out.
fn unequal_shafts(def: &CarDefinition, dt: f64) {
    let mut v = def.clone();
    let p = &mut v.params;
    p.driveline.shaft_lengths = Some([0.40, 0.70]);
    if let Some(c) = &mut p.centre_diff {
        c.front_shaft_lengths = Some([0.40, 0.70]);
    }
    let x = if p.layout() == DriveLayout::Front { FL } else { RL };
    let d = v.params.drivetrain();
    let k = d.shaft_stiffness();
    let speed = {
        let mut car = Car::new(v.clone());
        car.set_speed(17.0);
        if car.drivetrain().gear() == 2 {
            17.0
        } else {
            let front = d.layout() == DriveLayout::Front;
            let radius = if front { &def.front_tire } else { &def.rear_tire }.loaded_radius(def.static_load(front));
            4000.0 * std::f64::consts::TAU / 60.0 / d.overall_ratio(2) * radius
        }
    };
    let run = |def: &CarDefinition| {
        let mut car = Car::new(mean_torque(def));
        car.set_speed(speed);
        car.set_lever(Some(2));
        let mut shaft = Vec::new();
        let mut t = 0.0;
        let mut out = CarOutput::default();
        // Wheel torques at the shaft torque's first peak after the step.
        let mut first: Option<[f64; 2]> = None;
        let mut prev = (f64::MIN, [0.0; 2]);
        while t < 4.0 {
            let throttle = if t < 3.0 { hold_speed(&car, speed).0.min(0.3) } else { 1.0 };
            out = car.step(&Controls { throttle, clutch: Some(0.0), ..Default::default() }, dt);
            let w = out.drivetrain.wheel_torques;
            if t >= 3.0 - 0.1 {
                shaft.push(out.drivetrain.shaft_torque);
            }
            if t >= 3.0 && first.is_none() {
                if out.drivetrain.shaft_torque < prev.0 {
                    first = Some(prev.1);
                }
                prev = (out.drivetrain.shaft_torque, [w[x], w[x + 1]]);
            }
            t += dt;
        }
        let (f, ..) = ringing(&shaft[(0.1 / dt) as usize..], dt);
        let w = out.drivetrain.wheel_torques;
        let tw = car.drivetrain().twists();
        let [pl, pr] = first.unwrap_or_default();
        format!(
            "shunt {f:.1} Hz; wheel torques {pl:.0} / {pr:.0} N m at its first peak, {:.0} / {:.0} settled, twists {:.2} / {:.2} deg",
            w[x],
            w[x + 1],
            tw[x].to_degrees(),
            tw[x + 1].to_degrees()
        )
    };
    let mut open = v.clone();
    open.params.lsd = None;
    let mut held = v;
    let lsd = if held.params.lsd.is_some() { "the car's LSD" } else { "an LSD (40 N m + 0.3 / 0.2)" };
    held.params.lsd.get_or_insert(LsdParams { preload: 40.0, power_ramp: 0.3, coast_ramp: 0.2 });
    println!(
        "  unequal half-shafts 0.40 / 0.70 m (built in code; k {:.0} / {:.0} N m/rad, {:.0} in series), tip-in in 2 at {:.0} km/h:\n    open: {}\n    {lsd}: {}",
        k[x],
        k[x + 1],
        d.common_stiffness(),
        speed * 3.6,
        run(&open),
        run(&held),
    );
}

/// The aero map (APE-187): downforce and balance against heave and pitch
/// at the reference points, against yaw and roll, then what the running
/// car measures: coasting at speed and full braking from 75 m/s.
fn aero(def: &CarDefinition) {
    let a = &def.params.aero;
    let Some(map) = &a.map else {
        if a.downforce_area() > 0.0 {
            println!(
                "aero: fixed coefficients (no map): ClA {:.3} m^2 ({:.1} % front), CdA {:.3} m^2\n",
                a.downforce_area(),
                a.front_share() * 100.0,
                a.drag_area
            );
        } else {
            println!("aero: drag only (CdA {:.3} m^2), no downforce\n", a.drag_area);
        }
        return;
    };
    let wb = def.params.geometry.wheelbase;
    let xs = map.reference_x(wb);
    let half = 0.5 * (xs[1] - xs[0]);
    let [hf0, hr0] = map.ride_height;
    let r = a.reference();
    println!(
        "aero map: ride height {:.0} / {:.0} mm (front / rear) at rest, measured {:.2} / {:.2} m behind the front axle; there ClA {:.3} m^2 ({:.1} % front), CdA {:.3} m^2",
        hf0 * 1e3,
        hr0 * 1e3,
        xs[0],
        xs[1],
        r.total(),
        r.front_share() * 100.0,
        r.drag
    );
    let at = |hf: f64, hr: f64, yaw_deg: f64, roll_deg: f64| {
        a.coefficients(&AeroAttitude { ride_height: [hf, hr], yaw: yaw_deg.to_radians(), roll: roll_deg.to_radians() })
    };
    // Heave moves both reference points; pitch (ISO, + nose down) turns the
    // body about the point midway between them.
    let pitches = [-0.6, -0.3, 0.0, 0.3, 0.6];
    println!("  ClA total m^2 / balance % front, against heave (rows) and pitch (columns):");
    print!("    {:>10}", "heave mm");
    for p in pitches {
        print!(" {:>13}", format!("{p:+.1} deg"));
    }
    println!();
    for heave in [-25.0, -15.0, -5.0, 0.0, 5.0, 15.0] {
        print!("    {heave:>+10.0}");
        for p in pitches {
            let dz = half * f64::tan(f64::to_radians(p));
            let c = at(hf0 + heave * 1e-3 - dz, hr0 + heave * 1e-3 + dz, 0.0, 0.0);
            print!(" {:>13}", format!("{:.3} / {:.1}", c.total(), c.front_share() * 100.0));
        }
        println!();
    }
    println!(
        "    (0.3 deg of pitch is {:.1} mm at each reference point)",
        half * 0.3_f64.to_radians().tan() * 1e3
    );
    for (name, curve, yaw) in [("yaw", &map.yaw, true), ("roll", &map.roll, false)] {
        let Some(c) = curve else { continue };
        let cells: Vec<String> = c
            .angles_deg
            .iter()
            .map(|&d| {
                let k = if yaw { at(hf0, hr0, d, 0.0) } else { at(hf0, hr0, 0.0, d) };
                format!("{d:.0} deg {:.3} / {:.1} % / {:.3}", k.total(), k.front_share() * 100.0, k.drag)
            })
            .collect();
        println!("  {name} (ClA / balance / CdA): {}", cells.join(", "));
    }

    // The running car: ride heights measured each step.
    println!("  running car: {:>16} {:>15} {:>9} {:>15}", "ride height mm", "ClA F / R m^2", "balance", "downforce N");
    let line = |name: &str, out: &CarOutput| {
        let (h, c) = (out.aero.attitude.ride_height, out.aero.coefficients);
        println!(
            "    {name:<25} {:>6.1} / {:<6.1} {:>6.3} / {:<6.3} {:>7.1} % {:>15.0}",
            h[0] * 1e3,
            h[1] * 1e3,
            c.front,
            c.rear,
            c.front_share() * 100.0,
            out.aero.downforce[0] + out.aero.downforce[1]
        );
    };
    line("at rest", &settled(def));
    for speed in [50.0, 75.0] {
        let mut car = Car::new(def.clone());
        car.set_speed(speed);
        let mut out = CarOutput::default();
        for _ in 0..1500 {
            let (throttle, brake) = hold_speed(&car, speed);
            out = car.step(&Controls { throttle, brake, ..Default::default() }, 1e-3);
        }
        line(&format!("holding {speed:.0} m/s"), &out);
    }
    // Full braking from 75 m/s: the moment the balance is furthest forward.
    let mut car = Car::new(def.clone());
    car.set_speed(75.0);
    let (mut worst, mut t_worst, mut t) = (CarOutput::default(), 0.0, 0.0);
    while car.body_velocity().x > 30.0 {
        let out = car.step(&Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() }, 1e-3);
        t += 1e-3;
        if out.aero.coefficients.front_share() > worst.aero.coefficients.front_share() {
            (worst, t_worst) = (out, t);
        }
    }
    line(&format!("braking from 75, {:.0} ms in", t_worst * 1e3), &worst);
    println!();
}
