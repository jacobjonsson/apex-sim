//! Physical invariants of a car's simulated state (APE-334): what must
//! hold after every step whatever the inputs, so a run that breaks one has
//! gone wrong (a NaN, a runaway, a wheel pulling on the road) rather than
//! merely done something unexpected.
//!
//! [`check`] reads a car and its last step's output and returns every
//! invariant it breaks; it changes nothing, so a monitor can call it after
//! every step of any run (the scenarios do, `drive scenario`; the property
//! campaigns do, `tools/props`). [`snapshot`] is the state to print beside
//! a violation, enough to see what ran away.
//!
//! Each invariant says when it applies ([`INVARIANTS`]): the bounds are
//! plausibility limits far outside anything the car does on a track (a
//! barrier hit peaks near 70 g), not targets; a violation means the
//! simulation, not the driving, failed.
//!
//! [`Fault`]s break a car's state on purpose (`--inject nan@1500` in
//! `drive scenario` and `props`), to check that the checks catch it.

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use crate::car::{Car, CarOutput};
use crate::GRAVITY;
use serde::{Deserialize, Serialize};

/// Every invariant: its name and when it applies.
pub const INVARIANTS: [(&str, &str); 12] = [
    ("state.finite", "always: every number of the body, wheels and tires is finite"),
    ("output.finite", "always: the step's loads, forces, torques and engine speed are finite"),
    ("orientation.unit", "always: the attitude stays a unit quaternion (within 1e-6)"),
    ("position.bound", "always: the car stays within 100 km of the origin and above -1 km"),
    ("speed.bound", "always: under `max_speed` (the car cannot reach it)"),
    ("spin.bound", "always: the body's angular velocity under `max_spin`"),
    ("wheel_spin.bound", "always: every wheel under `max_wheel_spin`"),
    ("load.nonnegative", "the tires push on the ground, never pull: no wheel load below -1 N"),
    ("load.bound", "every wheel load under `max_load_g` times the car's weight (kerbs and barriers stay well under)"),
    ("accel.bound", "the acceleration felt under `max_accel_g` (a barrier hit peaks near 70 g)"),
    ("rpm.bound", "the engine under 1.5 times its rev limit, either way (a stalled engine turns backwards when the car rolls back in gear: APE-335)"),
    ("temperature.bound", "every tire node between `min_temp` and `max_temp`"),
];

/// The bounds the invariants hold the state to: plausibility limits, far
/// beyond anything the car does.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limits {
    /// [m/s]
    pub max_speed: f64,
    /// Body angular velocity [rad/s].
    pub max_spin: f64,
    /// A wheel's angular velocity [rad/s].
    pub max_wheel_spin: f64,
    /// A wheel's load as a share of the car's weight.
    pub max_load_g: f64,
    /// [g]
    pub max_accel_g: f64,
    /// Tire temperatures [K].
    pub min_temp: f64,
    pub max_temp: f64,
}

impl Default for Limits {
    fn default() -> Self {
        Self { max_speed: 150.0, max_spin: 60.0, max_wheel_spin: 600.0, max_load_g: 40.0, max_accel_g: 300.0, min_temp: 150.0, max_temp: 900.0 }
    }
}

/// An invariant broken: which, the number that broke it, the limit and
/// what exactly.
#[derive(Debug, Clone, PartialEq)]
pub struct Violation {
    pub invariant: &'static str,
    pub value: f64,
    pub limit: f64,
    pub detail: String,
}

impl std::fmt::Display for Violation {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}: {}", self.invariant, self.detail)
    }
}

const CORNERS: [&str; 4] = ["FL", "FR", "RL", "RR"];

/// Per corner, the names of its wheel's spin and its tire's three
/// temperature nodes, as `state.finite` reports them.
const WHEEL_STATE: [[&str; 4]; 4] = [
    ["wheel.FL.omega", "tire.FL.surface", "tire.FL.carcass", "tire.FL.gas"],
    ["wheel.FR.omega", "tire.FR.surface", "tire.FR.carcass", "tire.FR.gas"],
    ["wheel.RL.omega", "tire.RL.surface", "tire.RL.carcass", "tire.RL.gas"],
    ["wheel.RR.omega", "tire.RR.surface", "tire.RR.carcass", "tire.RR.gas"],
];

/// Per corner, the names of its load and tire forces, as `output.finite`
/// reports them.
const CORNER_OUTPUT: [[&str; 3]; 4] = [["FL.fz", "FL.fx", "FL.fy"], ["FR.fz", "FR.fx", "FR.fy"], ["RL.fz", "RL.fx", "RL.fy"], ["RR.fz", "RR.fx", "RR.fy"]];

/// Every invariant `car` breaks after a step that put out `out` (None: the
/// state alone, as before the first step). It reads the numbers against
/// fixed tables of names and builds text only for a violation, so a car
/// that breaks nothing costs no allocation (APE-397).
pub fn check(car: &Car, out: Option<&CarOutput>, limits: &Limits) -> Vec<Violation> {
    let mut v = Vec::new();
    let mut fail = |invariant: &'static str, value: f64, limit: f64, detail: String| v.push(Violation { invariant, value, limit, detail });
    let q = car.state.orientation;
    let temps = car.tire_temperatures();
    // Arrays sized by their literals and read through one chain: no
    // offsets to keep in step, no filler slot that would pass as finite.
    let body = [
        ("position.x", car.state.position.x),
        ("position.y", car.state.position.y),
        ("position.z", car.state.position.z),
        ("velocity.x", car.state.velocity.x),
        ("velocity.y", car.state.velocity.y),
        ("velocity.z", car.state.velocity.z),
        ("angular_velocity.x", car.state.angular_velocity.x),
        ("angular_velocity.y", car.state.angular_velocity.y),
        ("angular_velocity.z", car.state.angular_velocity.z),
        ("orientation.w", q.w),
        ("orientation.x", q.x),
        ("orientation.y", q.y),
        ("orientation.z", q.z),
    ];
    let wheels: [_; 4] = std::array::from_fn(|i| {
        let (n, t) = (WHEEL_STATE[i], temps[i]);
        [(n[0], car.wheel(i).omega()), (n[1], t.surface), (n[2], t.carcass), (n[3], t.gas)]
    });
    let state = || body.iter().chain(wheels.iter().flatten());
    if let Some((name, x)) = state().find(|(_, x)| !x.is_finite()) {
        let others = state().filter(|(_, x)| !x.is_finite()).count();
        fail("state.finite", *x, 0.0, format!("{name} = {x}{}", if others > 1 { format!(" (and {} more)", others - 1) } else { String::new() }));
        // Nothing else means much once the state is not finite.
        return v;
    }
    if let Some(out) = out {
        let whole = [
            ("steering_torque", out.steering_torque),
            ("rpm", out.drivetrain.rpm),
            ("acceleration.x", out.acceleration.x),
            ("acceleration.y", out.acceleration.y),
            ("acceleration.z", out.acceleration.z),
        ];
        let corners: [_; 4] = std::array::from_fn(|i| {
            let (n, k) = (CORNER_OUTPUT[i], &out.corners[i]);
            [(n[0], k.fz), (n[1], k.wheel.forces.fx), (n[2], k.wheel.forces.fy)]
        });
        if let Some((name, x)) = whole.iter().chain(corners.iter().flatten()).find(|(_, x)| !x.is_finite()) {
            fail("output.finite", *x, 0.0, format!("{name} = {x}"));
        }
    }
    let norm = (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z).sqrt();
    if (norm - 1.0).abs() > 1e-6 {
        fail("orientation.unit", norm, 1.0, format!("|q| = {norm:.9}"));
    }
    let p = car.state.position;
    if p.x.abs().max(p.y.abs()) > 1e5 || p.z < -1e3 {
        fail("position.bound", p.x.abs().max(p.y.abs()), 1e5, format!("at ({:.1}, {:.1}, {:.1}) m", p.x, p.y, p.z));
    }
    let speed = car.state.velocity.length();
    if speed > limits.max_speed {
        fail("speed.bound", speed, limits.max_speed, format!("{speed:.2} m/s over {} m/s", limits.max_speed));
    }
    let spin = car.state.angular_velocity.length();
    if spin > limits.max_spin {
        fail("spin.bound", spin, limits.max_spin, format!("{spin:.2} rad/s over {} rad/s", limits.max_spin));
    }
    for (i, c) in CORNERS.iter().enumerate() {
        let w = car.wheel(i).omega().abs();
        if w > limits.max_wheel_spin {
            fail("wheel_spin.bound", w, limits.max_wheel_spin, format!("{c} at {w:.1} rad/s over {} rad/s", limits.max_wheel_spin));
        }
        let t = temps[i];
        for (node, x) in [("surface", t.surface), ("carcass", t.carcass), ("gas", t.gas)] {
            if x < limits.min_temp || x > limits.max_temp {
                fail("temperature.bound", x, if x < limits.min_temp { limits.min_temp } else { limits.max_temp }, format!("{c} {node} at {x:.1} K, outside {}..{} K", limits.min_temp, limits.max_temp));
            }
        }
    }
    if let Some(out) = out {
        let weight = car.mass_properties().mass * GRAVITY;
        for (i, c) in CORNERS.iter().enumerate() {
            let fz = out.corners[i].fz;
            if fz < -1.0 {
                fail("load.nonnegative", fz, -1.0, format!("{c} pulls on the road: {fz:.1} N"));
            }
            if fz > limits.max_load_g * weight {
                fail("load.bound", fz, limits.max_load_g * weight, format!("{c} carries {:.1} kN, {:.1} times the car's weight", fz / 1e3, fz / weight));
            }
        }
        let a = out.acceleration.length() / GRAVITY;
        if a > limits.max_accel_g {
            fail("accel.bound", a, limits.max_accel_g, format!("{a:.1} g over {} g", limits.max_accel_g));
        }
        let rev = car.definition().params.engine.rev_limit_rpm;
        let rpm = out.drivetrain.rpm;
        if rpm.abs() > 1.5 * rev {
            fail("rpm.bound", rpm, 1.5 * rev, format!("{rpm:.0} rpm, beyond +-{:.0}", 1.5 * rev));
        }
    }
    v
}

/// A fault put into a car's state, to check the checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Fault {
    /// The velocity's x made NaN.
    Nan,
    /// The body spun up to 1000 rad/s.
    Spin,
    /// The car moved 5 km under the ground.
    Sink,
    /// The attitude quaternion scaled off unit length.
    Skew,
    /// The velocity nudged by 1 um/s: no invariant breaks; only running
    /// the same case twice and comparing (a repeat) can tell.
    Nudge,
}

impl Fault {
    pub const ALL: [(Fault, &'static str); 5] = [(Fault::Nan, "nan"), (Fault::Spin, "spin"), (Fault::Sink, "sink"), (Fault::Skew, "skew"), (Fault::Nudge, "nudge")];

    pub fn word(self) -> &'static str {
        Self::ALL.iter().find(|f| f.0 == self).map_or("?", |f| f.1)
    }

    /// Break `car` this way.
    pub fn apply(self, car: &mut Car) {
        match self {
            Fault::Nan => car.state.velocity.x = f64::NAN,
            Fault::Spin => car.state.angular_velocity.z = 1000.0,
            Fault::Sink => car.state.position.z -= 5000.0,
            Fault::Skew => car.state.orientation.w *= 1.001,
            Fault::Nudge => car.state.velocity.x += 1e-6,
        }
    }
}

/// A fault at a step (before it).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Inject {
    pub fault: Fault,
    pub step: u64,
}

impl Inject {
    /// `KIND@STEP` (`nan@1500`).
    pub fn parse(s: &str) -> Result<Self, String> {
        let (k, step) = s.split_once('@').ok_or(format!("--inject {s:?}: expected KIND@STEP (nan, spin, sink, skew, nudge)"))?;
        let fault = Fault::ALL.iter().find(|f| f.1 == k).map(|f| f.0).ok_or(format!("--inject {s:?}: no fault {k:?} (nan, spin, sink, skew, nudge)"))?;
        let step = step.parse().map_err(|_| format!("--inject {s:?}: {step:?} is not a step number"))?;
        Ok(Self { fault, step })
    }
}

impl std::fmt::Display for Inject {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}@{}", self.fault.word(), self.step)
    }
}

/// The car's state in one line: where, how fast, which way, the wheels'
/// speeds and loads, the engine (with `out`).
pub fn snapshot(car: &Car, out: Option<&CarOutput>) -> String {
    let p = car.state.position;
    let v = car.state.velocity;
    let w = car.state.angular_velocity;
    let q = car.state.orientation;
    let omegas: Vec<String> = (0..4).map(|i| format!("{:.2}", car.wheel(i).omega())).collect();
    let mut s = format!(
        "pos ({:.3}, {:.3}, {:.3}) m; vel ({:.3}, {:.3}, {:.3}) m/s; ang vel ({:.4}, {:.4}, {:.4}) rad/s; q ({:.6}, {:.6}, {:.6}, {:.6}); wheels [{}] rad/s",
        p.x, p.y, p.z, v.x, v.y, v.z, w.x, w.y, w.z, q.w, q.x, q.y, q.z, omegas.join(", ")
    );
    if let Some(o) = out {
        let fz: Vec<String> = o.corners.iter().map(|c| format!("{:.0}", c.fz)).collect();
        s += &format!("; loads [{}] N; {:.0} rpm, gear {}; accel ({:.2}, {:.2}, {:.2}) m/s^2", fz.join(", "), o.drivetrain.rpm, o.drivetrain.gear, o.acceleration.x, o.acceleration.y, o.acceleration.z);
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::car::Controls;
    use crate::params::CarDefinition;
    use std::path::Path;

    fn car() -> Car {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        Car::new(CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("the FF1600"))
    }

    /// A car driven hard for a few seconds breaks nothing.
    #[test]
    fn a_driven_car_holds_every_invariant() {
        let mut c = car();
        let limits = Limits::default();
        assert!(check(&c, None, &limits).is_empty());
        for k in 0..3000 {
            let steer = if k > 1500 { 1.5 } else { 0.0 };
            let out = c.step(&Controls { throttle: 1.0, steering_wheel_angle: steer, ..Controls::default() }, 1e-3);
            let v = check(&c, Some(&out), &limits);
            assert!(v.is_empty(), "step {k}: {v:?}\n{}", snapshot(&c, Some(&out)));
        }
    }

    /// Each kind of breakage is found and named.
    #[test]
    fn broken_states_are_found() {
        let limits = Limits::default();
        let mut c = car();
        let out = c.step(&Controls::default(), 1e-3);
        c.state.velocity.x = f64::NAN;
        let v = check(&c, Some(&out), &limits);
        assert_eq!(v.len(), 1);
        assert_eq!(v[0].invariant, "state.finite");
        assert!(v[0].detail.contains("velocity.x"), "{}", v[0].detail);

        let mut c = car();
        c.state.angular_velocity.z = 100.0;
        c.state.velocity.x = 200.0;
        let names: Vec<&str> = check(&c, None, &limits).iter().map(|v| v.invariant).collect();
        assert_eq!(names, ["speed.bound", "spin.bound"]);

        let mut c = car();
        c.state.orientation.w *= 1.01;
        assert_eq!(check(&c, None, &limits)[0].invariant, "orientation.unit");

        let c = car();
        let mut out = CarOutput::default();
        out.corners[2].fz = -50.0;
        out.drivetrain.rpm = 1000.0;
        let v = check(&c, Some(&out), &limits);
        assert_eq!(v.iter().map(|v| v.invariant).collect::<Vec<_>>(), ["load.nonnegative"]);
        assert!(v[0].detail.contains("RL"));
        assert!(snapshot(&c, Some(&out)).contains("loads [0, 0, -50, 0] N"));
    }

    /// The fixed tables name each corner's numbers as the check named
    /// them when it built the names every step.
    #[test]
    fn the_name_tables_follow_the_corners() {
        for (i, c) in CORNERS.iter().enumerate() {
            assert_eq!(WHEEL_STATE[i], [format!("wheel.{c}.omega"), format!("tire.{c}.surface"), format!("tire.{c}.carcass"), format!("tire.{c}.gas")]);
            assert_eq!(CORNER_OUTPUT[i], [format!("{c}.fz"), format!("{c}.fx"), format!("{c}.fy")]);
        }
        let mut c = car();
        c.state.velocity.y = f64::INFINITY;
        c.state.velocity.z = f64::NAN;
        assert_eq!(check(&c, None, &Limits::default())[0].detail, "velocity.y = inf (and 1 more)");
        let c = car();
        let mut out = CarOutput::default();
        out.corners[3].wheel.forces.fy = f64::NAN;
        assert_eq!(check(&c, Some(&out), &Limits::default())[0].detail, "RR.fy = NaN");
    }
}
