#![deny(clippy::disallowed_methods)]
use apex_core::fmath::PortableMath;
use apex_vehicle::invariants::{self, Limits};
pub use apex_vehicle::invariants::{Fault, Inject};
use apex_vehicle::{Car, CarDefinition, CarOutput, Controls, GRAVITY};
use serde::{Deserialize, Serialize};
use std::path::Path;

pub const DT: f64 = 1e-3;

pub const CAR: &str = "cars/ff1600_placeholder.toml";

#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed ^ 0x5DEE_CE66_D1CE_4E5B)
    }

    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    pub fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * ((self.next_u64() >> 11) as f64 / (1u64 << 53) as f64)
    }

    pub fn chance(&mut self, p: f64) -> bool {
        self.range(0.0, 1.0) < p
    }

    pub fn int(&mut self, lo: u64, hi: u64) -> u64 {
        lo + self.next_u64() % (hi - lo + 1)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Segment {
    pub dur: f64,
    pub throttle: f64,
    pub brake: f64,
    pub steer: f64,
}


#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Case {
    pub seed: u64,
    pub speed: f64,
    pub yaw_rate: f64,
    #[serde(default)]
    pub drop: f64,
    pub segments: Vec<Segment>,
    #[serde(default)]
    pub shift: [f64; 3],
    #[serde(default)]
    pub other: f64,
    #[serde(default)]
    pub inject: Option<Inject>,
}

impl Case {
    pub fn duration(&self) -> f64 {
        self.segments.iter().map(|s| s.dur).sum()
    }

    pub fn steps(&self) -> u64 {
        (self.duration() / DT).round() as u64
    }

    fn controls(&self, k: u64) -> Controls {
        let t = k as f64 * DT;
        let mut at = 0.0;
        for s in &self.segments {
            at += s.dur;
            if t < at - 1e-12 {
                return Controls { steering_wheel_angle: s.steer, throttle: s.throttle, brake: s.brake, clutch: None };
            }
        }
        self.segments.last().map_or(Controls::default(), |s| Controls { steering_wheel_angle: s.steer, throttle: s.throttle, brake: s.brake, clutch: None })
    }

    fn size(&self) -> f64 {
        self.duration() * 10.0
            + self.segments.len() as f64 * 5.0
            + self.speed.abs() / 10.0
            + self.yaw_rate.abs()
            + self.drop.abs()
            + self.segments.iter().map(|s| s.throttle.abs() + s.brake.abs() + s.steer.abs()).sum::<f64>()
            + self.shift.iter().map(|x| x.abs().min(1.0)).sum::<f64>()
    }
}

#[derive(Debug, Clone)]
pub struct Lab {
    pub def: CarDefinition,
    pub lock_pedal: f64,
    pub limits: Limits,
}

impl Lab {
    pub fn load(data: &Path, car: &str) -> Result<Self, String> {
        let def = CarDefinition::load(data, car).map_err(|e| format!("{car}: {e}"))?;
        let (_, lock_pedal) = apex_vehicle::validation::threshold_braking(&def, 100.0);
        Ok(Self { def, lock_pedal, limits: Limits::default() })
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Frame {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    pub mirror: bool,
    pub brake: Option<f64>,
    pub throttle: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sample {
    pub step: u64,
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub yaw_rate: f64,
    pub digest: u64,
    pub airborne: bool,
    pub slip: f64,
}

pub const SAMPLE: u64 = 10;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Failure {
    pub what: String,
    pub detail: String,
    pub step: Option<u64>,
    pub t: Option<f64>,
    pub state: Option<String>,
}

impl std::fmt::Display for Failure {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}: {}", self.what, self.detail)?;
        if let (Some(k), Some(t)) = (self.step, self.t) {
            write!(f, " (step {k}, t = {t:.3} s)")?;
        }
        Ok(())
    }
}

pub fn simulate(lab: &Lab, case: &Case, frame: Frame) -> Result<Vec<Sample>, Failure> {
    let mut car = Car::new(lab.def.clone());
    car.place(frame.x, frame.y, frame.yaw);
    car.set_speed(case.speed);
    let sign = if frame.mirror { -1.0 } else { 1.0 };
    car.state.angular_velocity.z = sign * case.yaw_rate;
    car.state.position.z += case.drop;
    let mut out_last: Option<CarOutput> = None;
    let mut samples = Vec::with_capacity((case.steps() / SAMPLE + 2) as usize);
    let sample = |k: u64, car: &Car, out: Option<&CarOutput>| {
        Sample {
            step: k,
            pos: [car.state.position.x, car.state.position.y, car.state.position.z],
            vel: [car.state.velocity.x, car.state.velocity.y, car.state.velocity.z],
            yaw_rate: car.state.orientation.rotate(car.state.angular_velocity).z,
            digest: car.state_digest(),
            airborne: out.is_some_and(|o| o.corners.iter().all(|c| c.fz <= 0.0)),
            slip: out.map_or(0.0, |o| o.corners.iter().map(|c| c.wheel.slip_ratio.abs()).fold(0.0, f64::max)),
        }
    };
    samples.push(sample(0, &car, None));
    for k in 0..case.steps() {
        if let Some(inj) = case.inject
            && inj.step == k
        {
            inj.fault.apply(&mut car);
            if let Some(v) = invariants::check(&car, out_last.as_ref(), &lab.limits).first() {
                return Err(Failure { what: v.invariant.to_string(), detail: v.detail.clone(), step: Some(k), t: Some(k as f64 * DT), state: Some(invariants::snapshot(&car, out_last.as_ref())) });
            }
        }
        let mut c = case.controls(k);
        c.steering_wheel_angle *= sign;
        if let Some(b) = frame.brake
            && c.brake > 0.0
        {
            c.brake = b;
        }
        if let Some(th) = frame.throttle
            && c.throttle > 0.0
        {
            c.throttle = th;
        }
        let out = car.step(&c, DT);
        let v = invariants::check(&car, Some(&out), &lab.limits);
        if let Some(v) = v.first() {
            return Err(Failure { what: v.invariant.to_string(), detail: v.detail.clone(), step: Some(k + 1), t: Some((k + 1) as f64 * DT), state: Some(invariants::snapshot(&car, Some(&out))) });
        }
        if (k + 1) % SAMPLE == 0 {
            samples.push(sample(k + 1, &car, Some(&out)));
        }
        out_last = Some(out);
    }
    Ok(samples)
}

#[derive(Debug)]
pub struct Property {
    pub name: &'static str,
    pub about: &'static str,
    pub assumes: &'static str,
    pub unit: &'static str,
    pub tolerance: f64,
    pub generate: fn(&mut Rng) -> Case,
    pub fit: fn(&mut Case),
    pub check: fn(&Lab, &Case, f64) -> Result<Option<f64>, Failure>,
}

fn segments(rng: &mut Rng, max: u64, long: f64, throttle: f64, brake: f64, steer: f64) -> Vec<Segment> {
    (0..rng.int(1, max))
        .map(|_| {
            let mut pick = |hi: f64| if hi > 0.0 && rng.chance(0.75) { rng.range(0.0, hi) } else { 0.0 };
            let throttle = pick(throttle);
            let brake = pick(brake);
            let steer = if steer > 0.0 && rng.chance(0.75) { rng.range(-steer, steer) } else { 0.0 };
            Segment { dur: rng.range(0.1, long), throttle, brake, steer }
        })
        .collect()
}

fn blank(seed: u64) -> Case {
    Case { seed, speed: 0.0, yaw_rate: 0.0, drop: 0.0, segments: Vec::new(), shift: [0.0; 3], other: 0.0, inject: None }
}

fn no_fit(_: &mut Case) {}

fn invariants_check(lab: &Lab, case: &Case, _: f64) -> Result<Option<f64>, Failure> {
    simulate(lab, case, Frame::default()).map(|_| Some(0.0))
}

fn path_error(a: &[Sample], b: &[Sample], tol: f64, map: impl Fn(&Sample) -> [f64; 2]) -> Result<f64, (f64, u64)> {
    if a.len() != b.len() {
        return Err((f64::INFINITY, a.len().min(b.len()) as u64 * SAMPLE));
    }
    let mut worst: f64 = 0.0;
    for (x, y) in a.iter().zip(b) {
        let m = map(y);
        let e = (x.pos[0] - m[0]).phypot(x.pos[1] - m[1]);
        worst = worst.max(e);
        if e.is_nan() || e > tol {
            return Err((e, x.step));
        }
    }
    Ok(worst)
}

fn diverged(what: &str, e: f64, step: u64, tol: f64, unit: &str) -> Failure {
    Failure { what: what.into(), detail: format!("{e:.3e} {unit} apart, over {tol:.1e} {unit}"), step: Some(step), t: Some(step as f64 * DT), state: None }
}

pub static PROPERTIES: [Property; 9] = [
    Property {
        name: "invariants",
        about: "every step of random driving holds the car's invariants (finite state, physical bounds: apex_vehicle::invariants)",
        assumes: "any start up to 60 m/s and 1 rad/s of yaw, any inputs (steering to +-4 rad at the wheel), up to 8 s",
        unit: "",
        tolerance: 0.0,
        generate: |rng| {
            let mut c = blank(0);
            c.speed = if rng.chance(0.2) { 0.0 } else { rng.range(0.0, 60.0) };
            c.yaw_rate = if rng.chance(0.5) { 0.0 } else { rng.range(-1.0, 1.0) };
            c.segments = segments(rng, 6, 2.0, 1.0, 1.0, 4.0);
            c
        },
        fit: no_fit,
        check: invariants_check,
    },
    Property {
        name: "determinism",
        about: "the same case twice gives the same state to the bit at every sample (Car::state_digest)",
        assumes: "always",
        unit: "",
        tolerance: 0.0,
        generate: |rng| {
            let mut c = blank(0);
            c.speed = rng.range(0.0, 50.0);
            c.yaw_rate = rng.range(-0.5, 0.5);
            c.segments = segments(rng, 4, 1.5, 1.0, 1.0, 3.0);
            c
        },
        fit: no_fit,
        check: |lab, case, _| {
            let a = simulate(lab, case, Frame::default())?;
            let b = simulate(lab, case, Frame::default())?;
            match a.iter().zip(&b).find(|(x, y)| x.digest != y.digest) {
                None => Ok(Some(0.0)),
                Some((x, _)) => Err(Failure { what: "determinism".into(), detail: "the second run's state differs".into(), step: Some(x.step), t: Some(x.step as f64 * DT), state: None }),
            }
        },
    },
    Property {
        name: "mirror",
        about: "steered the other way (and yawing the other way), the car drives the mirror image of its path: the FF1600 is left-right symmetric (no driver offset, the same corners each side). Measured: 4e-14 m apart at most over 400 cases",
        assumes: "a left-right symmetric car; below the grip limit (start 5..35 m/s, up to 0.6 rad at the wheel, under half throttle, no brake), up to 4 s",
        unit: "m",
        tolerance: 1e-9,
        generate: |rng| {
            let mut c = blank(0);
            c.speed = rng.range(5.0, 35.0);
            c.yaw_rate = rng.range(-0.2, 0.2);
            c.segments = segments(rng, 4, 1.0, 0.5, 0.0, 0.6);
            c
        },
        fit: |c| {
            for s in &mut c.segments {
                s.brake = 0.0;
                s.throttle = s.throttle.min(0.5);
                s.steer = s.steer.clamp(-0.6, 0.6);
            }
            c.speed = c.speed.max(5.0);
        },
        check: |lab, case, tol| {
            let a = simulate(lab, case, Frame::default())?;
            let b = simulate(lab, case, Frame { mirror: true, ..Frame::default() })?;
            path_error(&a, &b, tol, |s| [s.pos[0], -s.pos[1]]).map(Some).map_err(|(e, k)| diverged("mirror", e, k, tol, "m"))
        },
    },
    Property {
        name: "translation",
        about: "started somewhere else on level ground, the car drives the same path moved there (the ground and the car know no origin); doubles hold ~1e-12 of 5 km. Measured: 4e-11 m apart at most over 400 cases",
        assumes: "level ground everywhere (FlatGround); up to 5 km from the origin, any driving below 40 m/s, up to 4 s",
        unit: "m",
        tolerance: 1e-8,
        generate: |rng| {
            let mut c = blank(0);
            c.speed = rng.range(0.0, 40.0);
            c.yaw_rate = rng.range(-0.3, 0.3);
            c.segments = segments(rng, 4, 1.0, 1.0, 1.0, 2.0);
            c.shift = [rng.range(-5000.0, 5000.0), rng.range(-5000.0, 5000.0), 0.0];
            c
        },
        fit: no_fit,
        check: |lab, case, tol| {
            let a = simulate(lab, case, Frame::default())?;
            let (dx, dy) = (case.shift[0], case.shift[1]);
            let b = simulate(lab, case, Frame { x: dx, y: dy, ..Frame::default() })?;
            path_error(&a, &b, tol, |s| [s.pos[0] - dx, s.pos[1] - dy]).map(Some).map_err(|(e, k)| diverged("translation", e, k, tol, "m"))
        },
    },
    Property {
        name: "rotation",
        about: "started facing another way on level ground, the car drives the same path turned that way; rounding in the rotated frame grows apart only slowly below the limit. Measured: 2e-12 m apart at most over 400 cases",
        assumes: "level ground everywhere (FlatGround); below the grip limit (5..35 m/s, up to 0.6 rad at the wheel, under half throttle, no brake), up to 4 s",
        unit: "m",
        tolerance: 1e-8,
        generate: |rng| {
            let mut c = blank(0);
            c.speed = rng.range(5.0, 35.0);
            c.yaw_rate = rng.range(-0.2, 0.2);
            c.segments = segments(rng, 4, 1.0, 0.5, 0.0, 0.6);
            c.shift = [0.0, 0.0, rng.range(-std::f64::consts::PI, std::f64::consts::PI)];
            c
        },
        fit: |c| {
            for s in &mut c.segments {
                s.brake = 0.0;
                s.throttle = s.throttle.min(0.5);
                s.steer = s.steer.clamp(-0.6, 0.6);
            }
            c.speed = c.speed.max(5.0);
        },
        check: |lab, case, tol| {
            let a = simulate(lab, case, Frame::default())?;
            let th = case.shift[2];
            let b = simulate(lab, case, Frame { yaw: th, ..Frame::default() })?;
            let (s, c) = th.psin_cos();
            path_error(&a, &b, tol, |p| [c * p.pos[0] + s * p.pos[1], -s * p.pos[0] + c * p.pos[1]]).map(Some).map_err(|(e, k)| diverged("rotation", e, k, tol, "m"))
        },
    },
    Property {
        name: "coast",
        about: "off the pedals on level ground, the car does not speed up: drag, rolling resistance and engine braking only take energy (a yawing body's rotation may pass a little into speed, and the suspension's: allowed for by the tolerance, over half a second). Measured: never faster over 400 cases",
        assumes: "level ground, no throttle, no brake, from 10..50 m/s; checked while over 5 m/s (an idling engine in gear may creep a car at walking pace)",
        unit: "m/s",
        tolerance: 0.005,
        generate: |rng| {
            let mut c = blank(0);
            c.speed = rng.range(10.0, 50.0);
            c.yaw_rate = rng.range(-0.3, 0.3);
            c.segments = segments(rng, 4, 1.5, 0.0, 0.0, 2.0);
            c
        },
        fit: |c| {
            for s in &mut c.segments {
                s.throttle = 0.0;
                s.brake = 0.0;
            }
            c.speed = c.speed.max(10.0);
        },
        check: |lab, case, tol| {
            let a = simulate(lab, case, Frame::default())?;
            let speed = |s: &Sample| s.vel[0].phypot(s.vel[1]);
            let lag = (0.5 / (SAMPLE as f64 * DT)) as usize;
            let mut worst: f64 = f64::NEG_INFINITY;
            for j in lag..a.len() {
                if speed(&a[j]) < 5.0 {
                    break;
                }
                let gain = speed(&a[j]) - speed(&a[j - lag]);
                worst = worst.max(gain);
                if gain > tol {
                    return Err(Failure { what: "coast".into(), detail: format!("sped up {gain:.4} m/s over 0.5 s coasting, over {tol} m/s"), step: Some(a[j].step), t: Some(a[j].step as f64 * DT), state: None });
                }
            }
            Ok(Some(worst.max(0.0)))
        },
    },
    Property {
        name: "brake_monotone",
        about: "a firmer brake pedal below the lock stops the car in no more distance (straight, level ground). Measured: never more than 6e-6 m longer over 400 cases",
        assumes: "level ground, straight, from 10..40 m/s, both pedals 0.2 .. the pedal that stops shortest from 100 km/h (validation::threshold_braking), and no wheel locking in either stop (slip ratio over 0.25 above 1 m/s: the case says nothing, as from a low speed a lighter pedal can lock)",
        unit: "m",
        tolerance: 1e-3,
        generate: |rng| {
            let mut c = blank(0);
            c.speed = rng.range(10.0, 40.0);
            let p = rng.range(0.1, 1.0);
            c.segments = vec![Segment { dur: 12.0, throttle: 0.0, brake: p, steer: 0.0 }];
            c.other = rng.range(0.1, 1.0);
            c
        },
        fit: |c| {
            c.speed = c.speed.max(10.0);
            for s in &mut c.segments {
                s.throttle = 0.0;
                s.steer = 0.0;
                s.dur = s.dur.max(12.0);
                s.brake = s.brake.max(0.1);
            }
            c.other = c.other.max(0.1);
        },
        check: |lab, case, tol| {
            let scale = |p: f64| 0.2 + (lab.lock_pedal - 0.2) * ((p - 0.1) / 0.9).clamp(0.0, 1.0);
            let p = case.segments.first().map_or(0.5, |s| s.brake);
            let (soft, firm) = if scale(p) <= scale(case.other) { (scale(p), scale(case.other)) } else { (scale(case.other), scale(p)) };
            let dist = |pedal: f64| -> Result<(f64, bool), Failure> {
                let a = simulate(lab, case, Frame { brake: Some(pedal), ..Frame::default() })?;
                let stop = a.iter().position(|s| s.vel[0].phypot(s.vel[1]) < 0.3).ok_or(Failure { what: "brake_monotone".into(), detail: format!("did not stop at pedal {pedal:.3}"), step: None, t: None, state: None })?;
                let locked = a[..stop].iter().any(|s| s.slip > LOCK_SLIP && s.vel[0].phypot(s.vel[1]) > 1.0);
                Ok((a[stop].pos[0] - a[0].pos[0], locked))
            };
            let ((ds, ls), (df, lf)) = (dist(soft)?, dist(firm)?);
            if ls || lf {
                return Ok(None);
            }
            let longer = df - ds;
            if longer > tol {
                return Err(Failure { what: "brake_monotone".into(), detail: format!("pedal {firm:.3} stops in {df:.3} m, {longer:.3} m more than pedal {soft:.3} ({ds:.3} m)"), step: None, t: None, state: None });
            }
            Ok(Some(longer.max(0.0)))
        },
    },
    Property {
        name: "free_fall",
        about: "with every wheel off the ground the car falls at g: its velocity changes by -g t and by its aero drag alone (at most 1/2 rho CdA v^2 / m, summed over the fall); the suspension's droop moves the body against its unsprung masses for the first steps, so it is checked once the wheels have hung free for 0.2 s. The error is what is left beyond the drag's bound",
        assumes: "dropped from 0.3..1.5 m above its standing height at up to 3 m/s, no inputs: checked while every wheel is in the air",
        unit: "m/s",
        tolerance: 1e-4,
        generate: |rng| {
            let mut c = blank(0);
            c.speed = rng.range(0.0, 3.0);
            c.drop = rng.range(0.3, 1.5);
            c.segments = vec![Segment { dur: 0.8, throttle: 0.0, brake: 0.0, steer: 0.0 }];
            c
        },
        fit: |c| {
            c.drop = c.drop.max(0.3);
            c.speed = c.speed.min(3.0);
            c.yaw_rate = 0.0;
            for s in &mut c.segments {
                *s = Segment { dur: s.dur.max(0.4), throttle: 0.0, brake: 0.0, steer: 0.0 };
            }
        },
        check: |lab, case, tol| {
            let a = simulate(lab, case, Frame::default())?;
            let settle = (0.2 / (SAMPLE as f64 * DT)) as usize;
            let air: Vec<&Sample> = a.iter().skip(1).take_while(|s| s.airborne).collect();
            if air.len() <= settle + 1 {
                return Ok(None);
            }
            let k = 0.5 * 1.225 * lab.def.params.aero.drag_area / lab.def.params.mass.mass;
            let (s0, mut worst) = (air[settle], 0.0f64);
            let mut drag = 0.0;
            let mut prev = s0;
            for s in &air[settle + 1..] {
                let v2 = (0..3).map(|i| prev.vel[i].powi(2).max(s.vel[i].powi(2))).sum::<f64>();
                drag += k * v2 * (s.step - prev.step) as f64 * DT;
                prev = s;
                let t = (s.step - s0.step) as f64 * DT;
                let dvz = (s.vel[2] - s0.vel[2]) + GRAVITY * t;
                let dvh = (s.vel[0] - s0.vel[0]).phypot(s.vel[1] - s0.vel[1]);
                let e = (dvz.phypot(dvh) - drag).max(0.0);
                worst = worst.max(e);
                if e > tol {
                    return Err(Failure { what: "free_fall".into(), detail: format!("velocity off free fall by {:.5} m/s ({dvz:+.5} up, {dvh:.5} across), {e:.5} m/s beyond the drag's {drag:.5}, after {t:.2} s in the air", dvz.phypot(dvh)), step: Some(s.step), t: Some(s.step as f64 * DT), state: None });
                }
            }
            Ok(Some(worst))
        },
    },
    Property {
        name: "standstill",
        about: "a car at rest on level ground with the brake on stays where it is: the tires settle under the steering and the body's weight by under a millimetre (measured: 0.6 mm at most over 400 cases)",
        assumes: "level ground, at rest, brake 0.3..1, no throttle, steering anywhere, 2..5 s",
        unit: "m",
        tolerance: 2e-3,
        generate: |rng| {
            let mut c = blank(0);
            c.segments = vec![Segment { dur: rng.range(2.0, 5.0), throttle: 0.0, brake: rng.range(0.3, 1.0), steer: rng.range(-3.0, 3.0) }];
            c
        },
        fit: |c| {
            c.speed = 0.0;
            c.yaw_rate = 0.0;
            for s in &mut c.segments {
                s.throttle = 0.0;
                s.brake = s.brake.max(0.3);
            }
        },
        check: |lab, case, tol| {
            let a = simulate(lab, case, Frame::default())?;
            let o = a[0].pos;
            let mut worst: f64 = 0.0;
            for s in &a {
                let d = (s.pos[0] - o[0]).phypot(s.pos[1] - o[1]);
                worst = worst.max(d);
                if d > tol {
                    return Err(Failure { what: "standstill".into(), detail: format!("moved {d:.4} m with the brake on"), step: Some(s.step), t: Some(s.step as f64 * DT), state: None });
                }
            }
            Ok(Some(worst))
        },
    },
];

pub fn find(name: &str) -> Option<&'static Property> {
    PROPERTIES.iter().find(|p| p.name == name)
}

pub fn generate(p: &Property, seed: u64) -> Case {
    let mut c = (p.generate)(&mut Rng::new(seed.wrapping_mul(0x2545_F491_4F6C_DD1D) ^ fnv(p.name)));
    c.seed = seed;
    c
}

fn fnv(s: &str) -> u64 {
    let mut h = apex_core::digest::Fnv64::new();
    h.bytes(s.as_bytes());
    h.finish()
}

pub const LOCK_SLIP: f64 = 0.25;

pub fn check(lab: &Lab, p: &Property, case: &Case) -> Result<Option<f64>, Failure> {
    (p.check)(lab, case, p.tolerance)
}

fn candidates(c: &Case) -> Vec<Case> {
    let mut out = Vec::new();
    let n = c.segments.len();
    let mut with = |f: &dyn Fn(&mut Case)| {
        let mut x = c.clone();
        f(&mut x);
        if x != *c {
            out.push(x);
        }
    };
    for i in (0..n).rev() {
        if n > 1 {
            with(&|x| {
                x.segments.remove(i);
            });
        }
    }
    for i in 0..n {
        with(&|x| x.segments[i].dur = (x.segments[i].dur * 0.5).max(0.01));
        with(&|x| x.segments[i].steer = 0.0);
        with(&|x| x.segments[i].throttle = 0.0);
        with(&|x| x.segments[i].brake = 0.0);
        with(&|x| x.segments[i].steer *= 0.5);
        with(&|x| x.segments[i].throttle *= 0.5);
        with(&|x| x.segments[i].brake *= 0.5);
    }
    with(&|x| x.yaw_rate = 0.0);
    with(&|x| x.speed = 0.0);
    with(&|x| x.speed *= 0.5);
    with(&|x| x.drop *= 0.5);
    with(&|x| x.shift = [0.0; 3]);
    with(&|x| x.shift = x.shift.map(|v| v * 0.5));
    with(&|x| x.other *= 0.5);
    out
}

pub fn shrink(lab: &Lab, p: &Property, case: &Case, failure: &Failure, budget: usize) -> (Case, Failure, usize) {
    let mut best = case.clone();
    let mut fail = failure.clone();
    let mut tried = 0;
    'outer: while tried < budget {
        for mut cand in candidates(&best) {
            (p.fit)(&mut cand);
            if cand.size() >= best.size() || cand == best {
                continue;
            }
            tried += 1;
            if let Err(f) = check(lab, p, &cand)
                && f.what == fail.what
            {
                best = cand;
                fail = f;
                continue 'outer;
            }
            if tried >= budget {
                break 'outer;
            }
        }
        break;
    }
    (best, fail, tried)
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CaseFile {
    pub property: String,
    #[serde(default)]
    pub note: String,
    pub case: Case,
}

impl CaseFile {
    pub fn text(&self, p: &Property, failure: Option<&Failure>, rerun: &str) -> String {
        let mut s = format!("# props {}: {}\n# assumes: {}\n", p.name, p.about, p.assumes);
        if let Some(f) = failure {
            s += &format!("# failed: {f}\n");
            if let Some(st) = &f.state {
                s += &format!("# state there: {st}\n");
            }
        }
        s += &format!("# rerun: {rerun}\n");
        s + &toml::to_string(self).unwrap_or_default()
    }

    pub fn parse(text: &str) -> Result<Self, String> {
        let f: Self = toml::from_str(text).map_err(|e| e.to_string())?;
        find(&f.property).ok_or(format!("no property {:?}", f.property))?;
        Ok(f)
    }
}

pub const KEPT: &str = "props/cases";

pub fn kept(data: &Path) -> Result<Vec<(String, CaseFile)>, String> {
    let dir = data.join(KEPT);
    let mut files: Vec<_> = match std::fs::read_dir(&dir) {
        Ok(rd) => rd.filter_map(|e| e.ok().map(|e| e.path())).filter(|p| p.extension().is_some_and(|x| x == "toml")).collect(),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(e) => return Err(format!("{}: {e}", dir.display())),
    };
    files.sort();
    files
        .into_iter()
        .map(|p| {
            let shown = format!("data/{KEPT}/{}", p.file_name().and_then(|n| n.to_str()).unwrap_or_default());
            let text = std::fs::read_to_string(&p).map_err(|e| format!("{shown}: {e}"))?;
            CaseFile::parse(&text).map(|f| (shown.clone(), f)).map_err(|e| format!("{shown}: {e}"))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::OnceLock;

    fn data() -> std::path::PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    fn lab() -> &'static Lab {
        static LAB: OnceLock<Lab> = OnceLock::new();
        LAB.get_or_init(|| Lab::load(&data(), CAR).expect("the FF1600"))
    }

    #[test]
    fn every_property_holds() {
        const SEEDS: u64 = 12;
        let cases: Vec<(&Property, u64)> = PROPERTIES.iter().flat_map(|p| (1..=SEEDS).map(move |seed| (p, seed))).collect();
        let next = std::sync::atomic::AtomicUsize::new(0);
        let threads = std::thread::available_parallelism().map_or(4, |n| n.get()).min(cases.len());
        let mut results: Vec<(usize, Result<Option<f64>, Failure>)> = std::thread::scope(|s| {
            let workers: Vec<_> = (0..threads)
                .map(|_| {
                    s.spawn(|| {
                        let mut mine = Vec::new();
                        loop {
                            let k = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                            let Some(&(p, seed)) = cases.get(k) else { break };
                            mine.push((k, check(lab(), p, &generate(p, seed))));
                        }
                        mine
                    })
                })
                .collect();
            workers.into_iter().flat_map(|w| w.join().expect("a case panicked")).collect()
        });
        results.sort_by_key(|r| r.0);
        let mut bad = Vec::new();
        for (p, chunk) in PROPERTIES.iter().zip(results.chunks(SEEDS as usize)) {
            let mut worst: f64 = 0.0;
            for (k, r) in chunk {
                let seed = cases[*k].1;
                match r {
                    Ok(e) => worst = worst.max(e.unwrap_or(0.0)),
                    Err(f) => bad.push(format!("{} seed {seed}: {f}", p.name)),
                }
            }
            println!("{:<15} worst {worst:.3e} {} (tolerance {:.1e})", p.name, p.unit, p.tolerance);
        }
        assert!(bad.is_empty(), "{}", bad.join("\n"));
    }

    #[test]
    fn cases_repeat_from_their_seed() {
        for p in &PROPERTIES {
            assert_eq!(generate(p, 7), generate(p, 7), "{}", p.name);
            assert_ne!(generate(p, 7), generate(p, 8), "{}", p.name);
        }
    }

    #[test]
    fn injected_faults_fail_where_they_happen_and_shrink() {
        let p = find("invariants").unwrap();
        for (fault, invariant) in [(Fault::Nan, "state.finite"), (Fault::Spin, "spin.bound"), (Fault::Sink, "position.bound"), (Fault::Skew, "orientation.unit")] {
            let mut case = generate(p, 3);
            case.segments = vec![Segment { dur: 2.0, throttle: 0.6, brake: 0.0, steer: 0.4 }, Segment { dur: 1.5, throttle: 0.0, brake: 0.5, steer: -1.0 }];
            case.inject = Some(Inject { fault, step: 1234 });
            let f = check(lab(), p, &case).expect_err("the fault is caught");
            assert_eq!((f.what.as_str(), f.step), (invariant, Some(1234)), "{fault:?}: {f}");
            assert!(f.state.as_deref().is_some_and(|s| s.starts_with("pos (")), "{f:?}");
            let (small, sf, tried) = shrink(lab(), p, &case, &f, 400);
            assert_eq!((sf.what.as_str(), sf.step), (invariant, Some(1234)));
            assert!(tried > 0 && small.segments.len() == 1, "{fault:?}: {small:?}");
            let s = small.segments[0];
            assert!(small.speed == 0.0 && s.throttle == 0.0 && s.brake == 0.0 && s.steer == 0.0, "{fault:?}: {small:?}");
            assert!(small.duration() > 1.234 && small.duration() < 2.5, "{fault:?}: {:.3} s", small.duration());
        }
    }

    #[test]
    fn a_case_file_reruns() {
        let p = find("invariants").unwrap();
        let mut case = generate(p, 5);
        case.inject = Some(Inject { fault: Fault::Nan, step: 200 });
        case.segments[0].dur = case.segments[0].dur.max(0.3);
        let f = check(lab(), p, &case).unwrap_err();
        let file = CaseFile { property: p.name.into(), note: "test".into(), case: case.clone() };
        let text = file.text(p, Some(&f), "cargo run ...");
        assert!(text.contains("# failed: state.finite"), "{text}");
        let back = CaseFile::parse(&text).unwrap();
        assert_eq!(back, file);
        assert_eq!(check(lab(), p, &back.case).unwrap_err(), f);
        assert_eq!(Inject::parse("nan@200"), Ok(Inject { fault: Fault::Nan, step: 200 }));
        assert!(Inject::parse("boom@1").is_err() && Inject::parse("nan").is_err());
    }

    #[test]
    fn kept_cases_never_fail_again() {
        let kept = kept(&data()).expect("the kept cases read");
        assert!(!kept.is_empty());
        for (path, f) in kept {
            let p = find(&f.property).unwrap();
            if let Err(e) = check(lab(), p, &f.case) {
                panic!("{path}: {e}");
            }
        }
    }
}
