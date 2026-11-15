//! Car-to-car contact (APE-28).
//!
//! # Shapes
//!
//! Each car is a handful of capsules (a segment swept by a sphere) in its
//! body frame, from the CG: the four wheels, each four capsules through
//! the hub in the wheel's plane, 45 degrees apart, as long as the tire is
//! tall and as wide as its tread (so in plan the tire's stadium and from
//! the side its disc; open wheels touch other wheels first, and a wheel
//! over a wheel is the classic open-wheel accident), counting only its
//! deepest touch on each part it meets so a disc pushes as one; each
//! wheel's suspension at
//! hub height, out from the body, so another car's wheel cannot lodge
//! between a wheel and the gearbox or nose; the nose in two pieces
//! tapering forward; the tub and engine down the middle; the two
//! sidepods. Sizes come from the car's geometry and tires
//! ([`ContactShape::new`]); the bodywork's from the FF1600's (the drive
//! tool's `car_model.rs` draws it to the same numbers).
//!
//! # Forces
//!
//! Penalty contact: where two capsules overlap by `depth` along the
//! normal `n`, each gets a spring-damper force along `n` (stiffness
//! [`ContactParams::stiffness`], never pulling) plus friction against the sliding
//! velocity at the contact point (Coulomb, smoothed below
//! [`ContactParams::slip_speed`]), at the contact point: force and moment
//! on both 6-DOF bodies, equal and opposite. The car applies them over its
//! next step ([`crate::Car::apply_external`]). The spring is
//! hysteretic, as bodywork crumples: full stiffness while the overlap
//! grows, [`ContactParams::unload`] of it while it shrinks (blended over
//! a few cm/s of closing speed, so a steady push does not chatter), so a
//! hit gives back little of what it took. The damper comes in over the
//! first 2 cm of overlap, so a fast hit does not start with a jump.
//!
//! Wheels are not bodywork (APE-179): a wheel is its own spring, tyre and
//! suspension ([`ContactParams::wheel_stiffness`]), in series with what
//! it meets, and gives back much more of what it took
//! ([`ContactParams::wheel_unload`]), so touching wheels bounce apart. A
//! pair's unloading is each side's, weighted by how much of the overlap
//! that side takes. And a wheel's surface turns: friction works against
//! the sliding of the tread or sidewall, not the hub, so two wheels
//! touching tread to tread slide past each other (one is lifted, the
//! other pressed down) instead of locking together.
//!
//! The forces of step k come from the cars' states after step k - 1
//! ([`BodyState`]), so each car can be stepped on its own thread and both
//! sides of a contact work out the same force from the same numbers, bit
//! for bit: [`pair_forces`] is symmetric (it orders the pair). At 1 kHz
//! the lag is well inside what the spring needs (its period at the default
//! stiffness is ~45 ms between two cars).
//!
//! # Barriers
//!
//! A barrier is a run of [`Wall`]s: vertical slabs standing on the ground
//! along a segment, so thick and so tall, each as hard and as damped as
//! what it is made of (concrete, steel rail, tyres, fence; APE-29). A
//! capsule meets a wall where, seen from above, it comes within its radius
//! and the slab's half thickness of the segment and its height range
//! reaches the slab's: the push is horizontal, away from the wall, with
//! friction along it. A wall pushes out to the side the car's CG is on
//! (APE-178): a capsule driven past the slab's centre line in a hard hit
//! is pushed back the way it came, not on through, so a car never ends
//! up hooked in a barrier. [`WallMap`] finds the walls near a car (a grid of
//! cells). Walls do not move, so a car against them needs nothing from
//! any other thread.

use crate::{Car, CarDefinition};
use apex_core::math::{Quat, Vec3};

/// Which part of a car touched.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Part {
    /// FL, FR, RL, RR.
    Wheel(usize),
    /// The wishbones (and at the rear the driveshaft) from the body out to
    /// wheel FL, FR, RL, RR.
    Arm(usize),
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

/// The suspension arms' capsule: from this far out of the centre line
/// [m], as thick as the wishbones' spread at the upright [m].
const ARM_ROOT: f64 = 0.12;
const ARM_RADIUS: f64 = 0.06;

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
        // Heights from the ground to body frame (origin at the reference
        // point, the `[mass]` car's CG).
        let z = |h: f64| h - m.cg_height;
        // The wheels' horizontal capsules first (capsule i is wheel i), then
        // their arms, then the rest of each wheel's disc.
        let (mut capsules, mut arms, mut discs) = (Vec::new(), Vec::new(), Vec::new());
        for (i, front) in [(0, true), (1, true), (2, false), (3, false)] {
            let tire = if front { &def.front_tire } else { &def.rear_tire };
            let (radius, width) = (tire.mf.unloaded_radius, tire.structure.tread_width.max(0.12));
            let track = if front { p.geometry.track_front } else { p.geometry.track_rear };
            let x = if front { a } else { -b };
            let y = if i % 2 == 0 { 0.5 * track } else { -0.5 * track };
            let r = 0.5 * width;
            let half = (radius - r).max(0.0);
            let hub = Vec3::new(x, y, z(radius));
            // Four capsules through the hub in the wheel's plane, 45 deg
            // apart: from the side the tire's disc to within ~10 % of its
            // radius (APE-181: one along the ground left the tire's top and
            // bottom thirds untouchable, and another car's wheel sank into a
            // sidepod before it was pushed).
            for (k, deg) in [0.0f64, 45.0, 90.0, 135.0].into_iter().enumerate() {
                let (s, c) = deg.to_radians().sin_cos();
                let d = Vec3::new(c, 0.0, s) * half;
                let spoke = Capsule { a: hub - d, b: hub + d, r, part: Part::Wheel(i) };
                if k == 0 { capsules.push(spoke) } else { discs.push(spoke) }
            }
            // The suspension at hub height, from the body to the wheel's
            // inner face: without it another car's wheel fits between this
            // wheel and the gearbox or nose and is held there (APE-179).
            let inner = y.signum() * (y.abs() - r).max(ARM_ROOT);
            arms.push(Capsule { a: Vec3::new(x, y.signum() * ARM_ROOT, z(radius)), b: Vec3::new(x, inner, z(radius)), r: ARM_RADIUS, part: Part::Arm(i) });
        }
        capsules.extend(arms);
        capsules.extend(discs);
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
    /// Reference point (`Car::position`: the CG with no fuel aboard),
    /// world [m].
    pub position: Vec3,
    pub orientation: Quat,
    /// The reference point's velocity, world [m/s].
    pub velocity: Vec3,
    /// World frame [rad/s].
    pub angular_velocity: Vec3,
    /// Each wheel's spin about its axle, FL FR RL RR [rad/s], positive
    /// rolling forward.
    pub wheel_spin: [f64; 4],
}

impl BodyState {
    pub fn of(car: &Car) -> Self {
        Self {
            position: car.position,
            orientation: car.orientation,
            velocity: car.velocity,
            angular_velocity: car.orientation.rotate(car.angular_velocity),
            wheel_spin: std::array::from_fn(|i| car.wheel(i).omega()),
        }
    }

    /// Velocity of the body at world point `p` [m/s].
    fn velocity_at(&self, p: Vec3) -> Vec3 {
        self.velocity + self.angular_velocity.cross(p - self.position)
    }

    /// How fast capsule `cap`'s surface at world point `p` moves over the
    /// body [m/s]: on a wheel, its tread or sidewall turning about the hub
    /// (APE-179); nothing elsewhere. Two wheels touching tread to tread
    /// slide past each other at twice the road speed, up and down, so
    /// their friction lifts one and presses the other down instead of
    /// locking them together. It is tangent to the real tire, so it only
    /// ever enters the sliding, never the closing speed (the capsule's
    /// normal is not the tire's). The friction's torque on the wheel's
    /// spin is left out: a touch is short and the tire's own grip
    /// dominates it.
    fn spin_velocity(&self, cap: &Capsule, p: Vec3) -> Vec3 {
        let Part::Wheel(i) = cap.part else { return Vec3::ZERO };
        let hub = self.world((cap.a + cap.b) * 0.5);
        let axle = self.orientation.rotate(Vec3::Y);
        (axle * self.wheel_spin[i]).cross(p - hub)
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
    /// The spring's share while the overlap shrinks (crumpled bodywork
    /// does not spring back).
    pub unload: f64,
    /// A wheel's own stiffness, tyre and suspension in series [N/m]: in
    /// series with what it meets (APE-179).
    pub wheel_stiffness: f64,
    /// A wheel's spring's share while it unloads: rubber and steel spring
    /// back, so wheels that touch bounce apart rather than stay pressed
    /// together.
    pub wheel_unload: f64,
}

/// How far a wheel gives, tyre and suspension, before its rim and
/// wishbones meet what it hit [m] (APE-181). Past it the wheel is as hard
/// as bodywork and crumples like it: an AV-21's wheel used to squash
/// 0.23 m into another's in a 10 m/s side hit, its axis past the other's,
/// and the pair then held the cars into each other.
const WHEEL_TRAVEL: f64 = 0.05;

/// One side of a contact: how much it gives per newton [m/N] and the
/// share of its spring it gives back, as far as `travel` [m].
#[derive(Debug, Clone, Copy)]
struct Side {
    compliance: f64,
    unload: f64,
    travel: f64,
}

impl Side {
    /// A capsule of a car: a wheel springs, the body crumples. `body` is
    /// the body's own stiffness against this contact [N/m].
    fn of(part: Part, body: f64, params: &ContactParams) -> Self {
        match part {
            Part::Wheel(_) => Side { compliance: 1.0 / params.wheel_stiffness, unload: params.wheel_unload, travel: WHEEL_TRAVEL },
            _ => Side { compliance: 1.0 / body, unload: params.unload, travel: 0.0 },
        }
    }

    /// The spring force of sides `a` and `b` overlapping by `depth`,
    /// closing at `closing` [N]: the two in series, each giving back its
    /// share by how much of the overlap it takes, as far as their travel;
    /// past it `hard` [N/m] more, crumpling (`unload`).
    fn spring(a: Side, b: Side, hard: f64, unload: f64, depth: f64, closing: f64) -> f64 {
        let c = a.compliance + b.compliance;
        let (k, soft) = (1.0 / c, (a.compliance * a.unload + b.compliance * b.unload) / c);
        let travel = a.travel + b.travel;
        if travel <= 0.0 {
            return k * depth * loading(closing, soft);
        }
        k * depth.min(travel) * loading(closing, soft) + hard * (depth - travel).max(0.0) * loading(closing, unload)
    }
}

/// The damper comes in over the first 2 cm of overlap (as Hunt and
/// Crossley's does), so a fast hit does not start with a jump in force.
fn damping_in(depth: f64) -> f64 {
    (depth / 0.02).min(1.0)
}

/// The spring's share at closing speed `closing` [m/s]: 1 while the
/// overlap grows, `unload` while it shrinks, blended over +-5 cm/s.
fn loading(closing: f64, unload: f64) -> f64 {
    let t = ((closing + 0.05) / 0.1).clamp(0.0, 1.0);
    unload + (1.0 - unload) * t * t * (3.0 - 2.0 * t)
}

impl Default for ContactParams {
    /// Stiff enough that two cars closing at 20 m/s overlap by ~0.15 m;
    /// with the unloading, little comes back. Wheels a quarter as stiff
    /// as a body capsule, giving back 40 % (two wheels touching side by
    /// side part at about a third of their closing speed).
    fn default() -> Self {
        Self { stiffness: 4.0e6, damping: 4.0e3, friction: 0.5, slip_speed: 0.3, max_force: 1.0e6, unload: 0.05, wheel_stiffness: 2.0e6, wheel_unload: 0.4 }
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
    let from = out.len();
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
            // Each body capsule takes half a body pair's overlap.
            let side = |part| Side::of(part, 2.0 * params.stiffness, params);
            let spring = Side::spring(side(ca.part), side(cb.part), params.stiffness, params.unload, depth, closing);
            let push = (spring + params.damping * closing * damping_in(depth)).max(0.0);
            let slip = rel + a.spin_velocity(ca, point) - b.spin_velocity(cb, point);
            let slide = slip - normal * slip.dot(normal);
            let speed = slide.length();
            let friction = if speed > 1e-9 { slide * (-params.friction * push * (speed / params.slip_speed).min(1.0) / speed) } else { Vec3::ZERO };
            let mut force = normal * push + friction;
            let size = force.length();
            if size > params.max_force {
                force = force * (params.max_force / size);
            }
            keep_deepest(out, from, Contact { point, normal, depth, force_on_a: force, part_a: ca.part, part_b: cb.part, closing_speed: closing });
        }
    }
}

/// Add `c` to the contacts `out[from..]`, but a wheel's disc pushes as one
/// (its four capsules overlap each other): of its touches on the same part,
/// only the deepest counts.
fn keep_deepest(out: &mut Vec<Contact>, from: usize, c: Contact) {
    let wheel = |p: Part| matches!(p, Part::Wheel(_));
    if (wheel(c.part_a) || wheel(c.part_b))
        && let Some(k) = out[from..].iter_mut().find(|k| k.part_a == c.part_a && k.part_b == c.part_b)
    {
        if c.depth > k.depth {
            *k = c;
        }
        return;
    }
    out.push(c);
}

/// A barrier slab: along `a`-`b` seen from above (world x, y [m]), from
/// `bottom` to `top` [m], `half_thickness` either side, and how it
/// answers a car.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wall {
    pub a: [f64; 2],
    pub b: [f64; 2],
    pub bottom: f64,
    pub top: f64,
    pub half_thickness: f64,
    pub stiffness: f64,
    pub damping: f64,
    pub friction: f64,
    /// The spring's share while the overlap shrinks (APE-191): against
    /// concrete it is all the car's crush, which stays crushed (as
    /// [`ContactParams::unload`]); a rail flexes, tyres and a fence give,
    /// and they spring back, so a car is not held in them.
    pub unload: f64,
}

/// Closest point to `p` on segment `a`-`b` in 2D, and its parameter.
fn closest_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> ([f64; 2], f64) {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 1e-12 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
    ([a[0] + dx * t, a[1] + dy * t], t)
}

/// Where the capsule axis `p`-`q` comes nearest wall `w` seen from above,
/// for a car whose CG is at `cg` (APE-178): (distance, point on the axis,
/// point on the wall's centre line, normal out of the wall).
///
/// Beside the wall (the part of the axis whose foot falls on the wall's
/// segment) the distance is signed, positive on the CG's side of the
/// wall's line, and the normal is the line's towards the CG; so a capsule
/// pushed past the centre line in a hard hit is pushed back out the way
/// it came, harder the further it went, never on through. Beyond the
/// wall's ends the distance is to the end and the normal points away
/// from it (the slab's round end caps, so a polyline's joints are smooth).
fn nearest_on_wall(p: Vec3, q: Vec3, w: &Wall, cg: Vec3) -> (f64, Vec3, [f64; 2], Vec3) {
    let (dx, dy) = (w.b[0] - w.a[0], w.b[1] - w.a[1]);
    let len = dx.hypot(dy);
    let rel = |v: Vec3| (v.x - w.a[0], v.y - w.a[1]);
    // The wall's direction and its normal on the CG's side.
    let u = if len > 1e-9 { (dx / len, dy / len) } else { (1.0, 0.0) };
    let (cx, cy) = rel(cg);
    let side = if cx * -u.1 + cy * u.0 < 0.0 { -1.0 } else { 1.0 };
    let n = (-u.1 * side, u.0 * side);
    let along = |v: Vec3| rel(v).0 * u.0 + rel(v).1 * u.1;
    let across = |v: Vec3| rel(v).0 * n.0 + rel(v).1 * n.1;
    let foot = |t: f64| [w.a[0] + u.0 * t, w.a[1] + u.1 * t];
    let (sp, sq) = (along(p), along(q));
    // The axis at along-wall position `t` (a capsule square to the wall has
    // one position: either end).
    let on_axis = |t: f64| if (sq - sp).abs() > 1e-12 { p + (q - p) * ((t - sp) / (sq - sp)).clamp(0.0, 1.0) } else { p };
    let mut best: Option<(f64, Vec3, [f64; 2], Vec3)> = None;
    let mut consider = |c: (f64, Vec3, [f64; 2], Vec3)| {
        if best.is_none_or(|b| c.0 < b.0) {
            best = Some(c);
        }
    };
    // Beside the wall: across is linear along the axis, so its least is at
    // an end of the part beside it.
    let (lo, hi) = (sp.min(sq).max(0.0), sp.max(sq).min(len));
    if lo <= hi && len > 1e-9 {
        let ends = if (sq - sp).abs() > 1e-12 { [on_axis(lo), on_axis(hi)] } else { [p, q] };
        for x in ends {
            consider((across(x), x, foot(along(x).clamp(0.0, len)), Vec3::new(n.0, n.1, 0.0)));
        }
    }
    // Beyond each end: the nearest point of the axis's part out there.
    for (end, beyond) in [(w.a, sp.min(sq) < 0.0), (w.b, sp.max(sq) > len || len <= 1e-9)] {
        if !beyond {
            continue;
        }
        let t = closest_2d(end, [p.x, p.y], [q.x, q.y]).1;
        let x = p + (q - p) * t;
        let radial = Vec3::new(x.x - end[0], x.y - end[1], 0.0);
        let dist = radial.length();
        consider((dist, x, end, radial.try_normalize().unwrap_or(Vec3::new(n.0, n.1, 0.0))));
    }
    best.unwrap_or((f64::INFINITY, p, w.a, Vec3::new(n.0, n.1, 0.0)))
}

/// The car's capsules against `walls`, appended to `out` as contacts on
/// it (`part_b` means nothing for a wall). `params` caps the force.
pub fn wall_forces(shape: &ContactShape, car: &BodyState, walls: &[&Wall], params: &ContactParams, out: &mut Vec<Contact>) {
    for w in walls {
        // Each wheel's deepest touch on this wall.
        let from = out.len();
        for c in &shape.capsules {
            let (p, q) = (car.world(c.a), car.world(c.b));
            // The capsule's height range against the slab's.
            if p.z.min(q.z) - c.r > w.top || p.z.max(q.z) + c.r < w.bottom {
                continue;
            }
            let (dist, at, wall, normal) = nearest_on_wall(p, q, w, car.position);
            let depth = c.r + w.half_thickness - dist;
            if depth <= 0.0 {
                continue;
            }
            let point = Vec3::new(wall[0], wall[1], at.z) + normal * w.half_thickness;
            let rel = car.velocity_at(point);
            let closing = -rel.dot(normal);
            // The wall's numbers are its own and the bodywork's crush
            // together; a wheel adds its spring in series.
            let wall = Side { compliance: 1.0 / w.stiffness, unload: w.unload, travel: 0.0 };
            let spring = Side::spring(wall, Side::of(c.part, f64::INFINITY, params), w.stiffness, w.unload, depth, closing);
            let push = (spring + w.damping * closing * damping_in(depth)).max(0.0);
            let slip = rel + car.spin_velocity(c, point);
            let slide = slip - normal * slip.dot(normal);
            let speed = slide.length();
            let friction = if speed > 1e-9 { slide * (-w.friction * push * (speed / params.slip_speed).min(1.0) / speed) } else { Vec3::ZERO };
            let mut force = normal * push + friction;
            let size = force.length();
            if size > params.max_force {
                force = force * (params.max_force / size);
            }
            keep_deepest(out, from, Contact { point, normal, depth, force_on_a: force, part_a: c.part, part_b: Part::Tub, closing_speed: closing });
        }
    }
}

/// Walls by grid cell, to find those near a car quickly.
#[derive(Debug, Clone, Default)]
pub struct WallMap {
    pub walls: Vec<Wall>,
    cells: std::collections::HashMap<(i64, i64), Vec<u32>>,
}

impl WallMap {
    /// Cell size [m]: a wall is a few metres, a car reaches ~2 m.
    const CELL: f64 = 16.0;

    pub fn new(walls: Vec<Wall>) -> Self {
        let cell = Self::CELL;
        let mut cells: std::collections::HashMap<(i64, i64), Vec<u32>> = std::collections::HashMap::new();
        for (i, w) in walls.iter().enumerate() {
            let pad = w.half_thickness;
            let (x0, x1) = (w.a[0].min(w.b[0]) - pad, w.a[0].max(w.b[0]) + pad);
            let (y0, y1) = (w.a[1].min(w.b[1]) - pad, w.a[1].max(w.b[1]) + pad);
            for cx in (x0 / cell).floor() as i64..=(x1 / cell).floor() as i64 {
                for cy in (y0 / cell).floor() as i64..=(y1 / cell).floor() as i64 {
                    cells.entry((cx, cy)).or_default().push(i as u32);
                }
            }
        }
        Self { walls, cells }
    }

    /// The ids of the walls within about `reach` of `p`, each once, in
    /// index order (the same set and order wherever it is asked), into
    /// `ids`.
    pub fn near(&self, p: Vec3, reach: f64, ids: &mut Vec<u32>) {
        ids.clear();
        let c = Self::CELL;
        for cx in ((p.x - reach) / c).floor() as i64..=((p.x + reach) / c).floor() as i64 {
            for cy in ((p.y - reach) / c).floor() as i64..=((p.y + reach) / c).floor() as i64 {
                if let Some(v) = self.cells.get(&(cx, cy)) {
                    ids.extend_from_slice(v);
                }
            }
        }
        ids.sort_unstable();
        ids.dedup();
    }

    /// The contacts on a car of `shape` at `car` from the walls near it,
    /// appended to `out` (`ids`: scratch).
    pub fn forces(&self, shape: &ContactShape, car: &BodyState, params: &ContactParams, ids: &mut Vec<u32>, out: &mut Vec<Contact>) {
        self.near(car.position, shape.reach + 1.0, ids);
        if ids.is_empty() {
            return;
        }
        let near: Vec<&Wall> = ids.iter().map(|&i| &self.walls[i as usize]).collect();
        wall_forces(shape, car, &near, params, out);
    }
}

/// A wheel hit harder than this [N] bends it (with damage on).
pub const BEND_FROM: f64 = 60_000.0;
/// How fast it bends per unit of force over [`BEND_FROM`] [rad/s].
const BEND_RATE: f64 = 0.3;

/// Apply `contacts` (on `car`, of `shape`) over its next step of `dt`:
/// their force and moment, and, with damage on, bent toe where a wheel is
/// hit hard (APE-31), the way the hit turns the wheel about its upright.
pub fn apply(car: &mut Car, shape: &ContactShape, contacts: &[Contact], dt: f64) {
    if contacts.is_empty() {
        return;
    }
    let (f, m) = resultant(contacts, car.position);
    car.apply_external(f, m);
    if !car.damage().enabled {
        return;
    }
    let up = car.orientation.rotate(Vec3::Z);
    for c in contacts {
        let Part::Wheel(i) = c.part_a else { continue };
        let force = c.force_on_a.length();
        if force <= BEND_FROM {
            continue;
        }
        let Some(cap) = shape.capsules.iter().find(|k| k.part == c.part_a) else { continue };
        let centre = car.position + car.orientation.rotate((cap.a + cap.b) * 0.5);
        let turn = (c.point - centre).cross(c.force_on_a).dot(up);
        if turn != 0.0 {
            car.bend(i, turn.signum() * BEND_RATE * (force / BEND_FROM - 1.0) * dt);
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
        assert_eq!(s.capsules.len(), 25);
        assert!((1.8..2.6).contains(&s.reach), "reach {}", s.reach);
        // Wheels stand outboard of the body, capsule i wheel i.
        for (i, c) in s.capsules[..4].iter().enumerate() {
            assert_eq!(c.part, Part::Wheel(i));
        }
        let w = s.capsules[0];
        assert!(w.a.y > 0.6 && (w.b.x - w.a.x) > 0.25);
        // Its arm runs at hub height from the body to the wheel's inner face.
        let arm = s.capsules.iter().find(|c| c.part == Part::Arm(0)).unwrap();
        assert!(arm.a.y < 0.2 && (arm.b.y - (w.a.y - w.r)).abs() < 1e-9 && arm.a.z == w.a.z);
    }

    /// Two cars' states: `a` at the origin heading +x, `b` at `b_at`,
    /// both rolling at `speed` with their wheels turning to match.
    fn rolling(b_at: Vec3, speed: f64) -> (BodyState, BodyState) {
        let d = def();
        let spin = |front: bool| speed / if front { d.front_tire.mf.unloaded_radius } else { d.rear_tire.mf.unloaded_radius };
        let s = |p: Vec3| BodyState { position: p, velocity: Vec3::X * speed, wheel_spin: [spin(true), spin(true), spin(false), spin(false)], ..BodyState::default() };
        (s(Vec3::ZERO), s(b_at))
    }

    /// The front of one car's front left tread just into the back of the
    /// other's right rear, both at 30 m/s, the one behind drifting across
    /// at 0.5 m/s: the treads slide past each other at twice the road
    /// speed, so the friction lifts the wheel behind and presses the one
    /// ahead down, and hardly holds the drift (APE-179: a car's wheel on
    /// another's used to lock them together across).
    #[test]
    fn touching_treads_slide_with_the_spin() {
        let shape = ContactShape::new(&def());
        let params = ContactParams::default();
        let (fl, rr) = (shape.capsules[0], shape.capsules[3]);
        // B's rear right wheel just ahead of A's front left, in line.
        let gap = fl.b.x + fl.r - (rr.a.x - rr.r);
        let (mut a, b) = rolling(Vec3::new(gap - 0.01, fl.a.y - rr.a.y, 0.0), 30.0);
        a.velocity.y = 0.5;
        let mut on = Vec::new();
        pair_forces(&shape, &a, &shape, &b, &params, &mut on);
        assert_eq!(on.len(), 1, "{on:?}");
        let c = on[0];
        assert!((c.part_a, c.part_b) == (Part::Wheel(0), Part::Wheel(3)));
        let push = c.force_on_a.dot(c.normal);
        let friction = c.force_on_a - c.normal * push;
        assert!(friction.z > 0.9 * params.friction * push, "lifted: {friction:?} at {push:.0} N");
        assert!(friction.y.abs() < 0.05 * params.friction * push, "drift held by {:.0} N of {push:.0}", friction.y);
    }

    /// Side by side, one car's wheels drifting into the other's at 2 m/s
    /// across: the wheels spring back, so the cars part at a third of
    /// that or more (they used to part at a seventh and stay touching
    /// close, as if glued; APE-179), soon, and upright.
    #[test]
    fn touching_wheels_bounce_apart() {
        let shape = ContactShape::new(&def());
        let (fl, fr) = (shape.capsules[0], shape.capsules[1]);
        let mut a = car(0.0, 0.0, 0.0, 30.0);
        a.velocity.y = 2.0;
        let mut cars = [a, car(0.0, fl.a.y - fr.a.y + fl.r + fr.r + 0.02, 0.0, 30.0)];
        let (_, touching, first) = run(&mut cars, 1.0, 0.0);
        assert!(first.iter().all(|c| matches!((c.part_a, c.part_b), (Part::Wheel(0), Part::Wheel(1)) | (Part::Wheel(2), Part::Wheel(3)))), "{first:?}");
        assert!((5..80).contains(&touching), "touched {touching} ms");
        let parting = cars[1].velocity.y - cars[0].velocity.y;
        assert!(parting > 0.6, "part at {parting:.2} m/s");
        assert!(cars.iter().all(upright));
    }

    /// A wheel 20 cm up (riding over something) with the bottom of its
    /// tire 3 cm into the side of another car's sidepod: the disc touches
    /// and pushes it out sideways, as one contact (APE-181: the wheel's
    /// shape was a bar at hub height, and the tire's lower part went into
    /// the sidepod untouched). Lifted 40 cm, clear over it, nothing.
    #[test]
    fn a_tires_lower_part_meets_a_sidepod() {
        let shape = ContactShape::new(&def());
        let params = ContactParams::default();
        let (fr, pod) = (shape.capsules[1], shape.capsules.iter().find(|c| c.part == Part::Sidepod(1)).unwrap());
        // A's front right wheel's inner face 3 cm inside B's left sidepod's
        // outer face, over its middle.
        let y = pod.a.y + pod.r - 0.03 + fr.r - fr.a.y;
        let x = (pod.a.x + pod.b.x) * 0.5 - (fr.a.x + fr.b.x) * 0.5;
        let b = BodyState::default();
        let touches = |lift: f64| {
            let a = BodyState { position: Vec3::new(x, y, lift), ..BodyState::default() };
            let mut on = Vec::new();
            pair_forces(&shape, &a, &shape, &b, &params, &mut on);
            on
        };
        let on = touches(0.20);
        let hits: Vec<_> = on.iter().filter(|c| (c.part_a, c.part_b) == (Part::Wheel(1), Part::Sidepod(1))).collect();
        assert_eq!(hits.len(), 1, "{on:?}");
        assert!(hits[0].normal.y > 0.5 && hits[0].force_on_a.y > 0.0, "{:?}", hits[0]);
        assert!(touches(0.40).is_empty(), "clear above the sidepod");
    }

    /// A wheel pushed in beside another car's rear wheel, between it and
    /// the gearbox, meets that wheel's suspension and is pushed back out
    /// of the gap the way it came, not held in it.
    #[test]
    fn a_wheel_cannot_lodge_inside_another() {
        let shape = ContactShape::new(&def());
        let params = ContactParams::default();
        let (fl, rr) = (shape.capsules[0], shape.capsules[3]);
        // A's front left wheel 0.2 m inboard of B's right rear, its centre
        // 0.1 m behind the axle line.
        let at = Vec3::new((fl.a.x + fl.b.x) * 0.5 - (rr.a.x + rr.b.x) * 0.5 + 0.1, fl.a.y - rr.a.y - 0.2, 0.0);
        let (a, b) = rolling(at, 30.0);
        let mut on = Vec::new();
        pair_forces(&shape, &a, &shape, &b, &params, &mut on);
        let arm = on.iter().find(|c| c.part_a == Part::Wheel(0) && c.part_b == Part::Arm(3));
        assert!(arm.is_some_and(|c| c.force_on_a.x < 0.0), "{on:?}");
    }

    /// Head on at 10 m/s each: they meet nose first, stop and part slowly
    /// (the bodywork crumples), the overlap stays under 15 cm, both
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
        assert!((0.0..0.35).contains(&restitution), "restitution {restitution:.2}");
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

    /// A wall across x = `x`, `half` thick, as hard as `k` and damped by
    /// `c` [N/m, N s/m].
    fn wall_across(x: f64, half: f64, k: f64, c: f64, unload: f64) -> WallMap {
        WallMap::new(vec![Wall { a: [x, -20.0], b: [x, 20.0], bottom: -1.0, top: 1.0, half_thickness: half, stiffness: k, damping: c, friction: 0.4, unload }])
    }

    /// One car into `walls` for `seconds`: the deepest overlap and the
    /// hardest deceleration [m/s^2] it felt from them.
    fn into_walls(car: &mut Car, walls: &WallMap, seconds: f64, brake: f64) -> (f64, f64) {
        let shape = ContactShape::new(&def());
        let params = ContactParams::default();
        let (mut deepest, mut hardest) = (0.0f64, 0.0f64);
        let mut ids = Vec::new();
        for _ in 0..(seconds * 1000.0) as usize {
            let mut on = Vec::new();
            walls.forces(&shape, &BodyState::of(car), &params, &mut ids, &mut on);
            deepest = on.iter().map(|c| c.depth).fold(deepest, f64::max);
            let (f, m) = resultant(&on, car.position);
            hardest = hardest.max(f.length() / car.definition().params.mass.mass);
            car.apply_external(f, m);
            car.step(&Controls { brake, ..Controls::default() }, 1e-3);
            assert!(car.position.x.is_finite() && car.velocity.length() < 60.0);
        }
        (deepest, hardest)
    }

    /// Straight into a concrete wall at 20 m/s (72 km/h): the nose meets
    /// it, the car stops and comes back off it slowly (restitution under
    /// 0.3), upright, the overlap a crumple's depth.
    #[test]
    fn head_on_into_a_concrete_wall() {
        let mut c = car(0.0, 0.0, 0.0, 20.0);
        let walls = wall_across(6.0, 0.15, 1.5e6, 5.0e3, 0.05);
        let (deepest, hardest) = into_walls(&mut c, &walls, 1.0, 0.0);
        assert!(c.velocity.x < 0.5 && c.velocity.x > -4.0, "came back at {:.2} m/s", c.velocity.x);
        assert!(deepest < 0.45, "overlap {deepest:.3} m");
        assert!(hardest > 20.0 * 9.81 && hardest < 110.0 * 9.81, "peak {:.0} g", hardest / 9.81);
        assert!(upright(&c));
    }

    /// A tyre wall is softer: the same hit stops the car over a longer
    /// overlap, at a fraction of the concrete's peak.
    #[test]
    fn a_tyre_wall_is_softer_than_concrete() {
        let mut a = car(0.0, 0.0, 0.0, 20.0);
        let mut b = a.clone();
        let (d_concrete, g_concrete) = into_walls(&mut a, &wall_across(6.0, 0.15, 1.5e6, 5.0e3, 0.05), 1.0, 0.0);
        let (d_tyres, g_tyres) = into_walls(&mut b, &wall_across(6.0, 0.6, 2.0e5, 3.0e3, 0.25), 1.5, 0.0);
        assert!(d_tyres > 1.6 * d_concrete, "tyres {d_tyres:.2} m vs concrete {d_concrete:.2} m");
        assert!(g_tyres < 0.6 * g_concrete, "tyres {:.0} g vs concrete {:.0} g", g_tyres / 9.81, g_concrete / 9.81);
        assert!(b.velocity.x.abs() < 4.0 && upright(&b));
    }

    /// Glancing along a guard rail at 30 m/s, 10 degrees in: it is turned
    /// along the rail and runs on upright, still fast.
    #[test]
    fn a_glancing_hit_runs_along_the_rail() {
        let yaw = 10f64.to_radians();
        let mut c = car(0.0, 0.0, yaw, 30.0);
        let free = alone(c.clone(), 1.5);
        let walls = WallMap::new(vec![Wall { a: [-50.0, 3.0], b: [200.0, 3.0], bottom: -1.0, top: 0.5, half_thickness: 0.15, stiffness: 1.0e6, damping: 4.0e3, friction: 0.4, unload: 0.15 }]);
        let (deepest, _) = into_walls(&mut c, &walls, 1.5, 0.0);
        assert!(deepest > 0.0, "never reached the rail");
        assert!(c.position.y < 3.0, "went through: y {:.2}", c.position.y);
        assert!(c.velocity.y < 1.0, "still heading in: {:.2} m/s across", c.velocity.y);
        let lost = free.velocity.length() - c.velocity.length();
        assert!(lost < 10.0, "lost {lost:.1} m/s more than rolling free");
        assert!(upright(&c));
    }

    /// A capsule already past a wall's centre line, on the far side from
    /// the car's CG, is pushed back towards the CG, harder the further it
    /// went (APE-178: it used to be pulled on through, and the car hung
    /// in the barrier); so is one whose axis crosses the wall.
    #[test]
    fn a_wall_pushes_back_the_way_the_car_came() {
        let shape = ContactShape::new(&def());
        let params = ContactParams::default();
        let fence = |a: [f64; 2], b: [f64; 2]| Wall { a, b, bottom: -1.0, top: 1.0, half_thickness: 0.05, stiffness: 1.5e5, damping: 5.0e3, friction: 0.5, unload: 0.2 };
        let at = BodyState { position: Vec3::ZERO, ..BodyState::default() };
        let (fl, nose) = (shape.capsules[0], shape.capsules.iter().rfind(|c| c.part == Part::Nose).unwrap());
        // Along x, its left wheels' axes 5 and 10 cm past the line.
        for past in [0.05, 0.10] {
            let mut on = Vec::new();
            wall_forces(&shape, &at, &[&fence([-10.0, fl.a.y - past], [10.0, fl.a.y - past])], &params, &mut on);
            let wheels: Vec<_> = on.iter().filter(|c| matches!(c.part_a, Part::Wheel(0 | 2))).collect();
            assert_eq!(wheels.len(), 2, "{on:?}");
            for c in wheels {
                assert!(c.normal.y < -0.99 && c.force_on_a.y < 0.0, "{c:?}");
                assert!((c.depth - (fl.r + 0.05 + past)).abs() < 0.03, "{c:?}");
            }
        }
        // Across x, through the nose's tip.
        let x = nose.b.x - 0.05;
        let mut on = Vec::new();
        wall_forces(&shape, &at, &[&fence([x, -10.0], [x, 10.0])], &params, &mut on);
        let tip = on.iter().find(|c| c.part_a == Part::Nose).unwrap();
        assert!(tip.normal.x < -0.99, "{tip:?}");
    }

    /// Hard hits into a guard rail and a catch fence, nose first and
    /// sliding sideways, at 25 and 40 m/s: however deep the hit goes, the
    /// car ends on its own side, at rest or coming off, nothing of it past
    /// the barrier's centre line, and at most a wheel squashed against it
    /// (under 10 cm), pushed out. APE-178: parts of it used to end 0.5 m through
    /// the barrier, pulled in, the car hooked there, and at 40 m/s it went
    /// through a fence. APE-191: with the barrier unloading at 5 % the car
    /// sat 0.2-0.3 m in a rail or fence for seconds, held by its own
    /// tires' grip.
    #[test]
    fn hard_hits_leave_no_part_of_the_car_through_a_barrier() {
        let shape = ContactShape::new(&def());
        let params = ContactParams::default();
        for (half, k, c, mu, unload) in [(0.15, 1.0e6, 4.0e3, 0.35, 0.15), (0.05, 1.5e5, 5.0e3, 0.5, 0.2)] {
            let walls = WallMap::new(vec![Wall { a: [-100.0, 4.0], b: [100.0, 4.0], bottom: -1.0, top: 1.0, half_thickness: half, stiffness: k, damping: c, friction: mu, unload }]);
            for heading in [0.0f64, 90.0] {
                for speed in [25.0, 40.0] {
                    // Travelling +y into the wall along y = 4, heading
                    // `heading` from +y.
                    let mut car = car(0.0, 0.0, (90.0 - heading).to_radians(), 0.0);
                    car.velocity = Vec3::new(0.0, speed, 0.0);
                    let mut ids = Vec::new();
                    for _ in 0..2000 {
                        let mut on = Vec::new();
                        walls.forces(&shape, &BodyState::of(&car), &params, &mut ids, &mut on);
                        apply(&mut car, &shape, &on, 1e-3);
                        car.step(&Controls::default(), 1e-3);
                    }
                    let furthest = shape.capsules.iter().flat_map(|k| [k.a, k.b]).map(|p| (car.position + car.orientation.rotate(p)).y).fold(f64::MIN, f64::max);
                    let at = format!("half {half} at {heading} deg, {speed} m/s");
                    assert!(furthest < 4.0, "{at}: a part {:.2} m through", furthest - 4.0);
                    assert!(car.velocity.y < 0.05, "{at}: still going in at {:.2} m/s", car.velocity.y);
                    let mut on = Vec::new();
                    walls.forces(&shape, &BodyState::of(&car), &params, &mut ids, &mut on);
                    assert!(on.iter().all(|c| c.depth < 0.1 && matches!(c.part_a, Part::Wheel(_))), "{at}: held in: {on:?}");
                    assert!(on.iter().all(|c| c.normal.y < -0.99 && c.force_on_a.y <= 0.0), "{at}: a part pulled in: {on:?}");
                }
            }
        }
    }

    /// With damage on, a front wheel run into a wall at 15 m/s comes
    /// away with its toe bent (and the car then pulls); with it off, or a
    /// light touch, nothing bends.
    #[test]
    fn a_hard_wheel_hit_bends_the_toe() {
        let shape = ContactShape::new(&def());
        let params = ContactParams::default();
        let run = |damage: bool, speed: f64| {
            let mut c = car(0.0, 0.0, 0.0, speed);
            c.set_damage(damage);
            // A wall square across the left front wheel's path only.
            let fl = shape.capsules[0];
            let walls = WallMap::new(vec![Wall { a: [5.0, fl.a.y - 0.15], b: [5.0, fl.a.y + 0.6], bottom: -1.0, top: 1.0, half_thickness: 0.15, stiffness: 1.5e6, damping: 5.0e3, friction: 0.3, unload: 0.05 }]);
            let mut ids = Vec::new();
            for _ in 0..800 {
                let mut on = Vec::new();
                walls.forces(&shape, &BodyState::of(&c), &params, &mut ids, &mut on);
                apply(&mut c, &shape, &on, 1e-3);
                c.step(&Controls::default(), 1e-3);
            }
            c.damage().toe
        };
        let bent = run(true, 15.0);
        assert!(bent[0].abs() > 0.005, "toe {:?}", bent);
        assert!(bent[1..].iter().all(|t| *t == 0.0), "only the wheel hit: {bent:?}");
        assert_eq!(run(false, 15.0), [0.0; 4]);
        assert_eq!(run(true, 1.0), [0.0; 4]);
    }

    #[test]
    fn closest_points_between_segments() {
        let (a, b) = closest(Vec3::new(0.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.5, 1.0, -1.0), Vec3::new(0.5, 1.0, 1.0));
        assert!((a - Vec3::new(0.5, 0.0, 0.0)).length() < 1e-12 && (b - Vec3::new(0.5, 1.0, 0.0)).length() < 1e-12);
        let (a, b) = closest(Vec3::ZERO, Vec3::X, Vec3::new(2.0, 1.0, 0.0), Vec3::new(3.0, 1.0, 0.0));
        assert!((a - Vec3::X).length() < 1e-12 && (b - Vec3::new(2.0, 1.0, 0.0)).length() < 1e-12);
    }
}
