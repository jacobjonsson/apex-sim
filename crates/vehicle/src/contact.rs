//! A car against the track's barriers (APE-29). Car-to-car contact
//! (APE-28) went with the field of robot cars (APE-386): the sim is
//! practice only, one car on the track.
//!
//! # Shape
//!
//! Each car is a handful of capsules (a segment swept by a sphere) in its
//! body frame, from the CG: the four wheels, each four capsules through
//! the hub in the wheel's plane, 45 degrees apart, as long as the tire is
//! tall and as wide as its tread (so in plan the tire's stadium and from
//! the side its disc), counting only its deepest touch on each wall so a
//! disc pushes as one; each wheel's suspension at hub height, out from
//! the body; the nose in two pieces tapering forward; the tub and engine
//! down the middle; the two sidepods. Sizes come from the car's geometry
//! and tires ([`ContactShape::new`]); the bodywork's from the FF1600's
//! (the drive tool's `car_model.rs` draws it to the same numbers).
//!
//! # Forces
//!
//! Penalty contact: where a capsule overlaps a wall by `depth` along the
//! normal `n`, it gets a spring-damper force along `n` (never pulling)
//! plus friction against the sliding velocity at the contact point
//! (Coulomb, smoothed below [`ContactParams::slip_speed`]), at the
//! contact point. The car applies them over its next step
//! ([`crate::Car::apply_external`]). The spring is hysteretic: full
//! stiffness while the overlap grows, the wall's `unload` of it while it
//! shrinks (blended over a few cm/s of closing speed, so a steady push
//! does not chatter). The damper comes in over the first 2 cm of overlap,
//! so a fast hit does not start with a jump.
//!
//! Wheels are not bodywork (APE-179): a wheel is its own spring, tyre and
//! suspension ([`ContactParams::wheel_stiffness`]), in series with what
//! it meets, and gives back much more of what it took
//! ([`ContactParams::wheel_unload`]). And a wheel's surface turns:
//! friction works against the sliding of the tread or sidewall, not the
//! hub.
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
//! up hooked in a barrier. [`WallMap`] finds the walls near a car (a dense
//! grid of cells, then each wall's distance from the car's CG, APE-398).
//! Walls do not move, so a car against them needs nothing from any other
//! thread.

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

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
            // inner face (APE-179).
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
            position: car.state.position,
            orientation: car.state.orientation,
            velocity: car.state.velocity,
            angular_velocity: car.state.orientation.rotate(car.state.angular_velocity),
            wheel_spin: std::array::from_fn(|i| car.wheel(i).omega()),
        }
    }

    /// Velocity of the body at world point `p` [m/s].
    fn velocity_at(&self, p: Vec3) -> Vec3 {
        self.velocity + self.angular_velocity.cross(p - self.position)
    }

    /// How fast capsule `cap`'s surface at world point `p` moves over the
    /// body [m/s]: on a wheel, its tread or sidewall turning about the hub
    /// (APE-179); nothing elsewhere. It is tangent to the real tire, so it only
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

/// How a car meets the barriers (each wall has its own stiffness,
/// damping, friction and unloading).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactParams {
    /// Friction is full above this sliding speed, proportional below
    /// [m/s].
    pub slip_speed: f64,
    /// One capsule's force is capped here [N]: a deep overlap pushes
    /// hard, not explosively.
    pub max_force: f64,
    /// A wheel's own stiffness, tyre and suspension in series [N/m]: in
    /// series with what it meets (APE-179).
    pub wheel_stiffness: f64,
    /// A wheel's spring's share while it unloads: rubber and steel spring
    /// back.
    pub wheel_unload: f64,
}

/// How far a wheel gives, tyre and suspension, before its rim and
/// wishbones meet what it hit [m] (APE-181). Past it the wheel is as hard
/// as bodywork and crumples like it.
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
    /// A capsule of a car against a wall: a wheel springs; the body's
    /// crush is in the wall's own numbers, so it adds nothing in series.
    fn of(part: Part, params: &ContactParams) -> Self {
        match part {
            Part::Wheel(_) => Side { compliance: 1.0 / params.wheel_stiffness, unload: params.wheel_unload, travel: WHEEL_TRAVEL },
            _ => Side { compliance: 0.0, unload: 0.0, travel: 0.0 },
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
    /// Wheels 2 MN/m, giving back 40 %.
    fn default() -> Self {
        Self { slip_speed: 0.3, max_force: 1.0e6, wheel_stiffness: 2.0e6, wheel_unload: 0.4 }
    }
}

/// One capsule against a wall: the force on the car's part `part_a` at
/// `point`, world frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Contact {
    pub point: Vec3,
    /// Out of the wall, towards the car.
    pub normal: Vec3,
    pub depth: f64,
    pub force_on_a: Vec3,
    pub part_a: Part,
    /// Means nothing for a wall ([`Part::Tub`]).
    pub part_b: Part,
    /// Closing speed along the normal when it was measured [m/s] (positive:
    /// coming together).
    pub closing_speed: f64,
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

/// The car's capsules against the walls `ids` picks from `walls`,
/// appended to `out` as contacts on it (`part_b` means nothing for a
/// wall). `params` caps the force. By index, so a step need not collect
/// references to them (APE-318).
pub fn wall_forces(shape: &ContactShape, car: &BodyState, walls: &[Wall], ids: &[u32], params: &ContactParams, out: &mut Vec<Contact>) {
    for &i in ids {
        let w = &walls[i as usize];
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
            let spring = Side::spring(wall, Side::of(c.part, params), w.stiffness, w.unload, depth, closing);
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

/// A wall's centre line seen from above, for the cheap distance test
/// before the capsules' (APE-398): from `a` along `d` (to `b`), `inv_len2`
/// one over its length squared (0 for a point), `half` its half
/// thickness [m].
#[derive(Debug, Clone, Copy, PartialEq)]
struct Span {
    a: [f64; 2],
    d: [f64; 2],
    inv_len2: f64,
    half: f64,
}

impl Span {
    fn of(w: &Wall) -> Self {
        let d = [w.b[0] - w.a[0], w.b[1] - w.a[1]];
        let len2 = d[0] * d[0] + d[1] * d[1];
        Self { a: w.a, d, inv_len2: if len2 > 1e-12 { 1.0 / len2 } else { 0.0 }, half: w.half_thickness }
    }

    /// Squared distance from `(x, y)` to the centre line [m^2].
    fn distance2(&self, x: f64, y: f64) -> f64 {
        let (px, py) = (x - self.a[0], y - self.a[1]);
        let t = ((px * self.d[0] + py * self.d[1]) * self.inv_len2).clamp(0.0, 1.0);
        let (ex, ey) = (px - self.d[0] * t, py - self.d[1] * t);
        ex * ex + ey * ey
    }
}

/// Walls by grid cell, to find those near a car quickly (APE-398): a
/// dense grid over the walls' extent, each cell's wall ids (ascending) a
/// run of `items` from `starts[cell]` to `starts[cell + 1]`, as the
/// track's triangle grid; no hashing in a step.
#[derive(Debug, Clone, Default)]
pub struct WallMap {
    pub walls: Vec<Wall>,
    /// Each wall's centre line, by wall id.
    spans: Vec<Span>,
    /// The grid's lower corner (world x, y [m]) and size in cells.
    min: [f64; 2],
    dims: [usize; 2],
    starts: Vec<u32>,
    items: Vec<u32>,
    /// The thickest wall's half thickness [m]: how much further than a
    /// car's reach a wall's centre line can be and still touch it.
    max_half: f64,
}

impl WallMap {
    /// Cell size [m]: a wall is a few metres, a car reaches ~2 m.
    const CELL: f64 = 8.0;
    /// The distance test's allowance for rounding [m].
    const SLACK: f64 = 0.01;

    pub fn new(walls: Vec<Wall>) -> Self {
        let cell = Self::CELL;
        let spans: Vec<Span> = walls.iter().map(Span::of).collect();
        let max_half = walls.iter().map(|w| w.half_thickness).fold(0.0, f64::max);
        // Each wall's box, padded by its half thickness.
        let boxes: Vec<[f64; 4]> = walls
            .iter()
            .map(|w| {
                let pad = w.half_thickness;
                [w.a[0].min(w.b[0]) - pad, w.a[1].min(w.b[1]) - pad, w.a[0].max(w.b[0]) + pad, w.a[1].max(w.b[1]) + pad]
            })
            .collect();
        if boxes.is_empty() {
            return Self { walls, spans, starts: vec![0], max_half, ..Self::default() };
        }
        let min = [boxes.iter().map(|b| b[0]).fold(f64::MAX, f64::min), boxes.iter().map(|b| b[1]).fold(f64::MAX, f64::min)];
        let max = [boxes.iter().map(|b| b[2]).fold(f64::MIN, f64::max), boxes.iter().map(|b| b[3]).fold(f64::MIN, f64::max)];
        let dims = [((max[0] - min[0]) / cell).floor() as usize + 1, ((max[1] - min[1]) / cell).floor() as usize + 1];
        let cells_of = |b: &[f64; 4]| {
            let (x0, y0) = (((b[0] - min[0]) / cell).floor() as usize, ((b[1] - min[1]) / cell).floor() as usize);
            let (x1, y1) = ((((b[2] - min[0]) / cell).floor() as usize).min(dims[0] - 1), (((b[3] - min[1]) / cell).floor() as usize).min(dims[1] - 1));
            (y0..=y1).flat_map(move |y| (x0..=x1).map(move |x| y * dims[0] + x))
        };
        let mut starts = vec![0u32; dims[0] * dims[1] + 1];
        for b in &boxes {
            for c in cells_of(b) {
                starts[c + 1] += 1;
            }
        }
        for i in 1..starts.len() {
            starts[i] += starts[i - 1];
        }
        let mut fill = starts.clone();
        let mut items = vec![0u32; starts[starts.len() - 1] as usize];
        // In wall order, so each cell's run is ascending.
        for (i, b) in boxes.iter().enumerate() {
            for c in cells_of(b) {
                items[fill[c] as usize] = i as u32;
                fill[c] += 1;
            }
        }
        Self { walls, spans, min, dims, starts, items, max_half }
    }

    /// The ids of the walls whose centre line comes within `reach` plus
    /// its half thickness of `p` (seen from above), each once, in index
    /// order (the same set and order wherever it is asked), into `ids`.
    pub fn near(&self, p: Vec3, reach: f64, ids: &mut Vec<u32>) {
        ids.clear();
        if self.dims[0] == 0 {
            return;
        }
        let r = reach + self.max_half + Self::SLACK;
        let cell = |v: f64, lo: f64, n: usize| ((v - lo) / Self::CELL).floor().clamp(-1.0, n as f64) as isize;
        let (x0, x1) = (cell(p.x - r, self.min[0], self.dims[0]).max(0), cell(p.x + r, self.min[0], self.dims[0]));
        let (y0, y1) = (cell(p.y - r, self.min[1], self.dims[1]).max(0), cell(p.y + r, self.min[1], self.dims[1]));
        let (x1, y1) = (x1.min(self.dims[0] as isize - 1), y1.min(self.dims[1] as isize - 1));
        if x1 < x0 || y1 < y0 {
            return;
        }
        let mut cells = 0;
        for y in y0 as usize..=y1 as usize {
            for x in x0 as usize..=x1 as usize {
                let c = y * self.dims[0] + x;
                for &i in &self.items[self.starts[c] as usize..self.starts[c + 1] as usize] {
                    let s = &self.spans[i as usize];
                    let within = reach + s.half + Self::SLACK;
                    if s.distance2(p.x, p.y) <= within * within {
                        ids.push(i);
                    }
                }
                cells += 1;
            }
        }
        // A wall across cells is in each: sort and drop the repeats (only
        // when it can have any; the runs are each ascending already).
        if cells > 1 && ids.len() > 1 {
            ids.sort_unstable();
            ids.dedup();
        }
    }

    /// The contacts on a car of `shape` at `car` from the walls near it,
    /// appended to `out` (`ids`: scratch).
    ///
    /// Only a wall whose centre line comes within the car's reach and its
    /// half thickness of the car's CG can touch it, so no other wall is
    /// tested capsule by capsule (APE-398). Every point `x` of a capsule's
    /// axis is within the reach less the capsule's radius `r` of the CG
    /// (seen from above too), and `nearest_on_wall` finds a touch only
    /// where `x` is within `r` and the half thickness of the line, or
    /// beside the wall on the far side of its line from the CG: then the
    /// line is no further from the CG than `x` is.
    pub fn forces(&self, shape: &ContactShape, car: &BodyState, params: &ContactParams, ids: &mut Vec<u32>, out: &mut Vec<Contact>) {
        self.near(car.position, shape.reach, ids);
        if ids.is_empty() {
            return;
        }
        wall_forces(shape, car, &self.walls, ids, params, out);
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
    let (f, m) = resultant(contacts, car.state.position);
    car.apply_external(f, m);
    if !car.damage().enabled {
        return;
    }
    let up = car.state.orientation.rotate(Vec3::Z);
    for c in contacts {
        let Part::Wheel(i) = c.part_a else { continue };
        let force = c.force_on_a.length();
        if force <= BEND_FROM {
            continue;
        }
        let Some(cap) = shape.capsules.iter().find(|k| k.part == c.part_a) else { continue };
        let centre = car.state.position + car.state.orientation.rotate((cap.a + cap.b) * 0.5);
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
        c.state.velocity = Vec3::new(yaw.cos(), yaw.sin(), 0.0) * speed;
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

    fn upright(c: &Car) -> bool {
        c.state.orientation.rotate(Vec3::Z).z > 0.8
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
            let (f, m) = resultant(&on, car.state.position);
            hardest = hardest.max(f.length() / car.definition().params.mass.mass);
            car.apply_external(f, m);
            car.step(&Controls { brake, ..Controls::default() }, 1e-3);
            assert!(car.state.position.x.is_finite() && car.state.velocity.length() < 60.0);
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
        assert!(c.state.velocity.x < 0.5 && c.state.velocity.x > -4.0, "came back at {:.2} m/s", c.state.velocity.x);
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
        assert!(b.state.velocity.x.abs() < 4.0 && upright(&b));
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
        assert!(c.state.position.y < 3.0, "went through: y {:.2}", c.state.position.y);
        assert!(c.state.velocity.y < 1.0, "still heading in: {:.2} m/s across", c.state.velocity.y);
        let lost = free.state.velocity.length() - c.state.velocity.length();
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
            wall_forces(&shape, &at, &[fence([-10.0, fl.a.y - past], [10.0, fl.a.y - past])], &[0], &params, &mut on);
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
        wall_forces(&shape, &at, &[fence([x, -10.0], [x, 10.0])], &[0], &params, &mut on);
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
                    car.state.velocity = Vec3::new(0.0, speed, 0.0);
                    let mut ids = Vec::new();
                    for _ in 0..2000 {
                        let mut on = Vec::new();
                        walls.forces(&shape, &BodyState::of(&car), &params, &mut ids, &mut on);
                        apply(&mut car, &shape, &on, 1e-3);
                        car.step(&Controls::default(), 1e-3);
                    }
                    let furthest = shape.capsules.iter().flat_map(|k| [k.a, k.b]).map(|p| (car.state.position + car.state.orientation.rotate(p)).y).fold(f64::MIN, f64::max);
                    let at = format!("half {half} at {heading} deg, {speed} m/s");
                    assert!(furthest < 4.0, "{at}: a part {:.2} m through", furthest - 4.0);
                    assert!(car.state.velocity.y < 0.05, "{at}: still going in at {:.2} m/s", car.state.velocity.y);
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
}
