//! Car-to-car contact (APE-28).
//!
//! # Shapes
//!
//! Each car is a handful of capsules (a segment swept by a sphere) in its
//! body frame, from the CG: the four wheels, each a capsule along the
//! rolling direction at hub height, as long as the tire is tall and as
//! wide as its tread (so in plan and from the side it is the tire's
//! stadium; open wheels touch other wheels first, and a wheel over a
//! wheel is the classic open-wheel accident); the nose in two pieces
//! tapering forward; the tub and engine down the middle; the two
//! sidepods. Sizes come from the car's geometry and tires
//! ([`ContactShape::new`]); the bodywork's from the FF1600's (the drive
//! tool's `car_model.rs` draws it to the same numbers).
//!
//! # Forces
//!
//! Penalty contact: where two capsules overlap by `depth` along the
//! normal `n`, each gets a spring-damper force along `n` (stiffness
//! [`ContactParams::stiffness`], damping set for a restitution of about
//! 0.3 between two cars, never pulling) plus friction against the sliding
//! velocity at the contact point (Coulomb, smoothed below
//! [`ContactParams::slip_speed`]), at the contact point: force and moment
//! on both 6-DOF bodies, equal and opposite. The car applies them over its
//! next step ([`crate::Car::apply_external`]).
//!
//! The forces of step k come from the cars' states after step k - 1
//! ([`BodyState`]), so each car can be stepped on its own thread and both
//! sides of a contact work out the same force from the same numbers, bit
//! for bit: [`pair_forces`] is symmetric (it orders the pair). At 1 kHz
//! the lag is well inside what the spring needs (its period at the default
//! stiffness is ~45 ms between two cars).

use crate::{Car, CarDefinition};
use apex_core::math::{Quat, Vec3};

/// Which part of a car touched.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Part {
    /// FL, FR, RL, RR.
    Wheel(usize),
    Nose,
    Tub,
    /// +1 left, -1 right.
    Sidepod(i8),
}

impl Part {
    /// A front wheel (its hits reach the steering).
    pub fn is_front_wheel(self) -> bool {
        matches!(self, Part::Wheel(0 | 1))
    }
}

/// A segment from `a` to `b` swept by a sphere of radius `r`, body frame
/// from the CG [m].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Capsule {
    pub a: Vec3,
    pub b: Vec3,
    pub r: f64,
    pub part: Part,
}

/// A car's collision shape.
#[derive(Debug, Clone, PartialEq)]
pub struct ContactShape {
    pub capsules: Vec<Capsule>,
    /// Every capsule lies within this distance of the CG [m] (broad phase).
    pub reach: f64,
}

impl ContactShape {
    /// The shape of the car `def` describes (an FF1600-like single-seater).
    pub fn new(def: &CarDefinition) -> Self {
        let p = &def.params;
        let m = &p.mass;
        let a = p.geometry.wheelbase * (1.0 - m.weight_front);
        let b = p.geometry.wheelbase * m.weight_front;
        // Heights from the ground to body frame (origin at the CG).
        let z = |h: f64| h - m.cg_height;
        let mut capsules = Vec::new();
        for (i, front) in [(0, true), (1, true), (2, false), (3, false)] {
            let tire = if front { &def.front_tire } else { &def.rear_tire };
            let (radius, width) = (tire.mf.unloaded_radius, tire.structure.tread_width.max(0.12));
            let track = if front { p.geometry.track_front } else { p.geometry.track_rear };
            let x = if front { a } else { -b };
            let y = if i % 2 == 0 { 0.5 * track } else { -0.5 * track };
            let r = 0.5 * width;
            let half = (radius - r).max(0.0);
            capsules.push(Capsule { a: Vec3::new(x - half, y, z(radius)), b: Vec3::new(x + half, y, z(radius)), r, part: Part::Wheel(i) });
        }
        // The FF1600's body (`car_model.rs`, ground frame there too): the
        // nose from the scuttle to the tip, the tub and engine cover to the
        // gearbox, the sidepods between the axles.
        capsules.push(Capsule { a: Vec3::new(0.30, 0.0, z(0.32)), b: Vec3::new(1.20, 0.0, z(0.30)), r: 0.25, part: Part::Nose });
        capsules.push(Capsule { a: Vec3::new(1.20, 0.0, z(0.24)), b: Vec3::new(1.98, 0.0, z(0.18)), r: 0.13, part: Part::Nose });
        capsules.push(Capsule { a: Vec3::new(-b - 0.45, 0.0, z(0.34)), b: Vec3::new(0.30, 0.0, z(0.34)), r: 0.29, part: Part::Tub });
        for side in [1.0, -1.0] {
            capsules.push(Capsule { a: Vec3::new(-0.80, side * 0.38, z(0.20)), b: Vec3::new(0.0, side * 0.38, z(0.20)), r: 0.15, part: Part::Sidepod(side as i8) });
        }
        let reach = capsules.iter().map(|c| c.a.length().max(c.b.length()) + c.r).fold(0.0, f64::max);
        Self { capsules, reach }
    }
}

/// What contact needs of a car: where it is and how it moves.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BodyState {
    /// CG, world [m].
    pub position: Vec3,
    pub orientation: Quat,
    /// CG velocity, world [m/s].
    pub velocity: Vec3,
    /// World frame [rad/s].
    pub angular_velocity: Vec3,
}

impl BodyState {
    pub fn of(car: &Car) -> Self {
        Self { position: car.position, orientation: car.orientation, velocity: car.velocity, angular_velocity: car.orientation.rotate(car.angular_velocity) }
    }

    /// Velocity of the body at world point `p` [m/s].
    fn velocity_at(&self, p: Vec3) -> Vec3 {
        self.velocity + self.angular_velocity.cross(p - self.position)
    }

    fn world(&self, p: Vec3) -> Vec3 {
        self.position + self.orientation.rotate(p)
    }
}

/// How hard and how slippery cars are against each other.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactParams {
    /// [N/m] per overlapping capsule pair.
    pub stiffness: f64,
    /// [N s/m], against the closing speed only.
    pub damping: f64,
    /// Sliding friction coefficient (carbon and rubber on each other).
    pub friction: f64,
    /// Friction is full above this sliding speed, proportional below
    /// [m/s].
    pub slip_speed: f64,
    /// One pair's force is capped here [N]: a deep overlap (a car dropped
    /// into another) pushes hard, not explosively.
    pub max_force: f64,
}

impl Default for ContactParams {
    /// Stiff enough that two cars closing at 20 m/s overlap by ~0.15 m,
    /// damped for a restitution of ~0.3 between two 500 kg cars.
    fn default() -> Self {
        Self { stiffness: 4.0e6, damping: 2.0e4, friction: 0.5, slip_speed: 0.3, max_force: 4.0e5 }
    }
}

/// One touching capsule pair: the force on car `a` (car `b` gets the
/// opposite) at `point`, world frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Contact {
    pub point: Vec3,
    /// From `b` to `a`.
    pub normal: Vec3,
    pub depth: f64,
    pub force_on_a: Vec3,
    pub part_a: Part,
    pub part_b: Part,
    /// Closing speed along the normal when it was measured [m/s] (positive:
    /// coming together).
    pub closing_speed: f64,
}

impl Contact {
    /// The same contact seen from `b`.
    pub fn flipped(&self) -> Self {
        Self { normal: -self.normal, force_on_a: -self.force_on_a, part_a: self.part_b, part_b: self.part_a, ..*self }
    }
}

/// Closest points between segments `p1 q1` and `p2 q2`: (on the first,
/// on the second).
fn closest(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3) -> (Vec3, Vec3) {
    let (d1, d2, r) = (q1 - p1, q2 - p2, p1 - p2);
    let (a, e, f) = (d1.dot(d1), d2.dot(d2), d2.dot(r));
    let (mut s, mut t);
    if a <= 1e-12 && e <= 1e-12 {
        return (p1, p2);
    }
    if a <= 1e-12 {
        s = 0.0;
        t = (f / e).clamp(0.0, 1.0);
    } else {
        let c = d1.dot(r);
        if e <= 1e-12 {
            t = 0.0;
            s = (-c / a).clamp(0.0, 1.0);
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            s = if denom > 1e-12 { ((b * f - c * e) / denom).clamp(0.0, 1.0) } else { 0.0 };
            t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
        }
    }
    (p1 + d1 * s, p2 + d2 * t)
}

/// Every touching capsule pair between car `a` and car `b`, appended to
/// `out` (forces on `a`). Symmetric: `pair_forces(b, a)` gives the same
/// contacts flipped, to the bit, so each side can work out its own.
pub fn pair_forces(shape_a: &ContactShape, a: &BodyState, shape_b: &ContactShape, b: &BodyState, params: &ContactParams, out: &mut Vec<Contact>) {
    // One order for the arithmetic, whichever side asks.
    if order_key(a) > order_key(b) {
        let from = out.len();
        pair_forces_ordered(shape_b, b, shape_a, a, params, out);
        for c in &mut out[from..] {
            *c = c.flipped();
        }
    } else {
        pair_forces_ordered(shape_a, a, shape_b, b, params, out);
    }
}

/// A total order on states (by position, then velocity), so two cars agree
/// on which is first.
fn order_key(s: &BodyState) -> [u64; 6] {
    let k = |x: f64| {
        let b = x.to_bits();
        if b >> 63 == 1 { !b } else { b | (1 << 63) }
    };
    [k(s.position.x), k(s.position.y), k(s.position.z), k(s.velocity.x), k(s.velocity.y), k(s.velocity.z)]
}

fn pair_forces_ordered(shape_a: &ContactShape, a: &BodyState, shape_b: &ContactShape, b: &BodyState, params: &ContactParams, out: &mut Vec<Contact>) {
    if (a.position - b.position).length() > shape_a.reach + shape_b.reach {
        return;
    }
    for ca in &shape_a.capsules {
        let (pa, qa) = (a.world(ca.a), a.world(ca.b));
        for cb in &shape_b.capsules {
            let (pb, qb) = (b.world(cb.a), b.world(cb.b));
            let (xa, xb) = closest(pa, qa, pb, qb);
            let d = xa - xb;
            let dist = d.length();
            let depth = ca.r + cb.r - dist;
            if depth <= 0.0 {
                continue;
            }
            // From b to a; through the segments' centres if they cross.
            let normal = d.try_normalize().or_else(|| (a.position - b.position).try_normalize()).unwrap_or(Vec3::Z);
            let point = xb + normal * (cb.r - 0.5 * depth);
            let rel = a.velocity_at(point) - b.velocity_at(point);
            let closing = -rel.dot(normal);
            let push = (params.stiffness * depth + params.damping * closing).max(0.0);
            let slide = rel - normal * rel.dot(normal);
            let speed = slide.length();
            let friction = if speed > 1e-9 { slide * (-params.friction * push * (speed / params.slip_speed).min(1.0) / speed) } else { Vec3::ZERO };
            let mut force = normal * push + friction;
            let size = force.length();
            if size > params.max_force {
                force = force * (params.max_force / size);
            }
            out.push(Contact { point, normal, depth, force_on_a: force, part_a: ca.part, part_b: cb.part, closing_speed: closing });
        }
    }
}

/// The force and moment about its CG [N, N m, world] that `contacts`
/// (forces on it) put on a car whose CG is at `cg`.
pub fn resultant(contacts: &[Contact], cg: Vec3) -> (Vec3, Vec3) {
    contacts.iter().fold((Vec3::ZERO, Vec3::ZERO), |(f, m), c| (f + c.force_on_a, m + (c.point - cg).cross(c.force_on_a)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Controls;
    use std::path::Path;

    fn def() -> CarDefinition {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        CarDefinition::load(&data, "cars/ff1600_placeholder.toml").unwrap()
    }

    /// A car at (x, y) heading `yaw`, settled on flat ground, moving at
    /// `speed` along its heading.
    fn car(x: f64, y: f64, yaw: f64, speed: f64) -> Car {
        let mut c = Car::new(def());
        c.place(x, y, yaw);
        for _ in 0..1500 {
            c.step(&Controls::default(), 1e-3);
        }
        c.velocity = Vec3::new(yaw.cos(), yaw.sin(), 0.0) * speed;
        c
    }

    /// `c` alone for `seconds`, no controls: where its speed goes without
    /// contact (it engine-brakes and rolls).
    fn alone(mut c: Car, seconds: f64) -> Car {
        for _ in 0..(seconds * 1000.0) as usize {
            c.step(&Controls::default(), 1e-3);
        }
        c
    }

    /// Two cars stepped together with contact (forces from the last
    /// step's states, as the drive tool does), `brake` on both, until
    /// `seconds` or 50 ms after they part; returns the deepest overlap,
    /// the steps they touched and the first contacts.
    fn run(cars: &mut [Car; 2], seconds: f64, brake: f64) -> (f64, usize, Vec<Contact>) {
        let shape = ContactShape::new(&def());
        let params = ContactParams::default();
        let (mut deepest, mut touching) = (0.0f64, 0);
        let mut first = Vec::new();
        for _ in 0..(seconds * 1000.0) as usize {
            let (s0, s1) = (BodyState::of(&cars[0]), BodyState::of(&cars[1]));
            let (mut on0, mut on1) = (Vec::new(), Vec::new());
            pair_forces(&shape, &s0, &shape, &s1, &params, &mut on0);
            pair_forces(&shape, &s1, &shape, &s0, &params, &mut on1);
            // Each side's own working is the other's, flipped.
            assert_eq!(on0.len(), on1.len());
            for (x, y) in on0.iter().zip(&on1) {
                assert_eq!(*x, y.flipped());
            }
            if !on0.is_empty() {
                touching += 1;
                if first.is_empty() {
                    first = on0.clone();
                }
            } else if touching > 0 {
                touching += 1_000_000;
                if touching > 50 * 1_000_000 {
                    break;
                }
            }
            deepest = on0.iter().map(|c| c.depth).fold(deepest, f64::max);
            for (car, on) in cars.iter_mut().zip([&on0, &on1]) {
                let (f, m) = resultant(on, car.position);
                car.apply_external(f, m);
                car.step(&Controls { brake, ..Controls::default() }, 1e-3);
                assert!(car.position.x.is_finite() && car.velocity.length() < 60.0, "exploded: {:?}", car.velocity);
            }
        }
        (deepest, touching % 1_000_000, first)
    }

    fn upright(c: &Car) -> bool {
        c.orientation.rotate(Vec3::Z).z > 0.8
    }

    #[test]
    fn the_shape_covers_the_car() {
        let s = ContactShape::new(&def());
        assert_eq!(s.capsules.len(), 9);
        assert!((1.8..2.6).contains(&s.reach), "reach {}", s.reach);
        // Wheels stand outboard of the body.
        let w = s.capsules.iter().find(|c| c.part == Part::Wheel(0)).unwrap();
        assert!(w.a.y > 0.6 && (w.b.x - w.a.x) > 0.25);
    }

    /// Head on at 10 m/s each: they meet nose first, stop and bounce back
    /// a little (restitution ~0.3), the overlap stays under 15 cm, both
    /// stay upright, and the momentum they trade is equal and opposite.
    #[test]
    fn head_on() {
        let mut cars = [car(0.0, 0.0, 0.0, 10.0), car(7.0, 0.0, std::f64::consts::PI, 10.0)];
        let p0 = cars[0].velocity + cars[1].velocity;
        let (deepest, touching, first) = run(&mut cars, 1.0, 0.0);
        assert!(touching > 10, "never touched");
        assert!(first.iter().any(|c| c.part_a == Part::Nose && c.part_b == Part::Nose), "{first:?}");
        assert!(deepest < 0.15, "overlap {deepest:.3} m");
        let (v0, v1) = (cars[0].velocity.x, cars[1].velocity.x);
        assert!(v0 < 0.0 && v1 > 0.0, "bounced back: {v0:.2} {v1:.2}");
        let restitution = (v1 - v0) / 20.0;
        assert!((0.1..0.6).contains(&restitution), "restitution {restitution:.2}");
        // Equal masses: the sum of their horizontal velocities hardly
        // changes (the contact is equal and opposite; the tires add
        // rolling resistance, the same both ways). Vertically the ground
        // acts: both bounce on their springs after the hit.
        let sum = cars[0].velocity + cars[1].velocity - p0;
        assert!(sum.x.hypot(sum.y) < 0.05, "{:?} {:?}", cars[0].velocity, cars[1].velocity);
        assert!(cars.iter().all(upright));
    }

    /// Side by side, one drifting into the other at 2 m/s across: they
    /// touch side to side (wheels or sidepods), push apart (the one hit
    /// moves off sideways, the other stops drifting), and part upright,
    /// still at speed.
    #[test]
    fn side_swipe() {
        let mut a = car(0.0, 0.0, 0.0, 30.0);
        let b = car(0.4, 1.75, 0.0, 30.0);
        a.velocity.y = 2.0;
        let mut cars = [a, b];
        let (deepest, touching, first) = run(&mut cars, 0.8, 0.0);
        assert!(touching > 5, "never touched");
        assert!(first.iter().all(|c| c.normal.y < -0.5), "pushed apart sideways: {first:?}");
        assert!(deepest < 0.1, "overlap {deepest:.3} m");
        assert!(cars[0].velocity.y < 1.0, "a deflected: {:.2}", cars[0].velocity.y);
        assert!(cars[1].velocity.y > 0.3, "b pushed away: {:.2}", cars[1].velocity.y);
        assert!(cars.iter().all(|c| upright(c) && c.velocity.x > 25.0));
    }

    /// One car's left front wheel runs into the other's right rear wheel
    /// (the cars offset across by a track): the wheels touch first, and
    /// nothing else, and the front car is pushed on.
    #[test]
    fn wheel_to_wheel() {
        let shape = ContactShape::new(&def());
        let (fl, rr) = (shape.capsules[0], shape.capsules[3]);
        // Across: the front-left wheel's line on the other's right rear.
        let dy = fl.a.y - rr.a.y;
        let gap = fl.b.x + fl.r - (rr.a.x - rr.r);
        let mut cars = [car(0.0, 0.0, 0.0, 14.0), car(gap + 0.3, dy, 0.0, 10.0)];
        let (_, touching, first) = run(&mut cars, 0.5, 0.0);
        assert!(touching > 3, "never touched");
        assert!(first.iter().all(|c| c.part_a == Part::Wheel(0) && c.part_b == Part::Wheel(3)), "{first:?}");
        // As long as the run took, the car ahead alone.
        let t = cars[1].position.x - (gap + 0.3);
        let ahead = alone(car(gap + 0.3, dy, 0.0, 10.0), (t / 10.0).min(0.5));
        assert!(cars[1].velocity.x > ahead.velocity.x + 0.5, "pushed on: {:.2} vs {:.2} alone", cars[1].velocity.x, ahead.velocity.x);
        assert!(cars.iter().all(upright));
    }

    /// Pushing: the car behind under part throttle against the one ahead
    /// on the brakes, nose to tail for 4 s. The contact settles (no
    /// growing oscillation), the overlap stays small, nothing explodes.
    #[test]
    fn a_long_push_stays_stable() {
        let shape = ContactShape::new(&def());
        let params = ContactParams::default();
        let len = shape.capsules.iter().map(|c| c.b.x.max(c.a.x) + c.r).fold(0.0, f64::max) - shape.capsules.iter().map(|c| c.a.x.min(c.b.x) - c.r).fold(0.0, f64::min);
        let mut cars = [car(0.0, 0.0, 0.0, 2.0), car(len - 0.02, 0.0, 0.0, 2.0)];
        let mut late = Vec::new();
        for k in 0..4000 {
            let (s0, s1) = (BodyState::of(&cars[0]), BodyState::of(&cars[1]));
            let (mut on0, mut on1) = (Vec::new(), Vec::new());
            pair_forces(&shape, &s0, &shape, &s1, &params, &mut on0);
            pair_forces(&shape, &s1, &shape, &s0, &params, &mut on1);
            let controls = [Controls { throttle: 0.4, ..Controls::default() }, Controls { brake: 0.5, ..Controls::default() }];
            for ((car, on), c) in cars.iter_mut().zip([&on0, &on1]).zip(controls) {
                let (f, m) = resultant(on, car.position);
                car.apply_external(f, m);
                car.step(&c, 1e-3);
            }
            if k > 3000 {
                late.push(on0.iter().map(|c| c.depth).fold(0.0, f64::max));
            }
            assert!(cars.iter().all(|c| c.velocity.length() < 15.0 && upright(c)));
        }
        let (lo, hi) = late.iter().fold((f64::INFINITY, 0.0f64), |(lo, hi), &d| (lo.min(d), hi.max(d)));
        assert!(hi < 0.05, "overlap up to {hi:.3} m");
        assert!(hi - lo < 0.01, "still shaking: {lo:.4} .. {hi:.4} m");
    }

    #[test]
    fn closest_points_between_segments() {
        let (a, b) = closest(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.5, 1.0, -1.0), Vec3::new(0.5, 1.0, 1.0));
        assert!((a - Vec3::new(0.5, 0.0, 0.0)).length() < 1e-12 && (b - Vec3::new(0.5, 1.0, 0.0)).length() < 1e-12);
        let (a, b) = closest(Vec3::ZERO, Vec3::X, Vec3::new(2.0, 1.0, 0.0), Vec3::new(3.0, 1.0, 0.0));
        assert!((a - Vec3::X).length() < 1e-12 && (b - Vec3::new(2.0, 1.0, 0.0)).length() < 1e-12);
    }
}
