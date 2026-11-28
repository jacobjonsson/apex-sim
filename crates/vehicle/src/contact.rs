#![deny(clippy::disallowed_types)]

use apex_core::fmath::PortableMath;
use crate::{Car, CarDefinition};
use apex_core::math::{Quat, Vec3};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Part {
    Wheel(usize),
    Arm(usize),
    Nose,
    Tub,
    Sidepod(i8),
}

impl Part {
    pub fn is_front_wheel(self) -> bool {
        matches!(self, Part::Wheel(0 | 1))
    }
}

const ARM_ROOT: f64 = 0.12;
const ARM_RADIUS: f64 = 0.06;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Capsule {
    pub a: Vec3,
    pub b: Vec3,
    pub r: f64,
    pub part: Part,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ContactShape {
    pub capsules: Vec<Capsule>,
    pub reach: f64,
}

impl ContactShape {
    pub fn new(def: &CarDefinition) -> Self {
        let p = &def.params;
        let m = &p.mass;
        let a = p.geometry.wheelbase * (1.0 - m.weight_front);
        let b = p.geometry.wheelbase * m.weight_front;
        let z = |h: f64| h - m.cg_height;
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
            for (k, deg) in [0.0f64, 45.0, 90.0, 135.0].into_iter().enumerate() {
                let (s, c) = deg.to_radians().psin_cos();
                let d = Vec3::new(c, 0.0, s) * half;
                let spoke = Capsule { a: hub - d, b: hub + d, r, part: Part::Wheel(i) };
                if k == 0 { capsules.push(spoke) } else { discs.push(spoke) }
            }
            let inner = y.signum() * (y.abs() - r).max(ARM_ROOT);
            arms.push(Capsule { a: Vec3::new(x, y.signum() * ARM_ROOT, z(radius)), b: Vec3::new(x, inner, z(radius)), r: ARM_RADIUS, part: Part::Arm(i) });
        }
        capsules.extend(arms);
        capsules.extend(discs);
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

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BodyState {
    pub position: Vec3,
    pub orientation: Quat,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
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

    fn velocity_at(&self, p: Vec3) -> Vec3 {
        self.velocity + self.angular_velocity.cross(p - self.position)
    }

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

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ContactParams {
    pub slip_speed: f64,
    pub max_force: f64,
    pub wheel_stiffness: f64,
    pub wheel_unload: f64,
}

const WHEEL_TRAVEL: f64 = 0.05;

#[derive(Debug, Clone, Copy)]
struct Side {
    compliance: f64,
    unload: f64,
    travel: f64,
}

impl Side {
    fn of(part: Part, params: &ContactParams) -> Self {
        match part {
            Part::Wheel(_) => Side { compliance: 1.0 / params.wheel_stiffness, unload: params.wheel_unload, travel: WHEEL_TRAVEL },
            _ => Side { compliance: 0.0, unload: 0.0, travel: 0.0 },
        }
    }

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

fn damping_in(depth: f64) -> f64 {
    (depth / 0.02).min(1.0)
}

fn loading(closing: f64, unload: f64) -> f64 {
    let t = ((closing + 0.05) / 0.1).clamp(0.0, 1.0);
    unload + (1.0 - unload) * t * t * (3.0 - 2.0 * t)
}

impl Default for ContactParams {
    fn default() -> Self {
        Self { slip_speed: 0.3, max_force: 1.0e6, wheel_stiffness: 2.0e6, wheel_unload: 0.4 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Contact {
    pub point: Vec3,
    pub normal: Vec3,
    pub depth: f64,
    pub force_on_a: Vec3,
    pub part_a: Part,
    pub part_b: Part,
    pub closing_speed: f64,
}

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
    pub unload: f64,
}

fn closest_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> ([f64; 2], f64) {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 1e-12 { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
    ([a[0] + dx * t, a[1] + dy * t], t)
}

fn nearest_on_wall(p: Vec3, q: Vec3, w: &Wall, cg: Vec3) -> (f64, Vec3, [f64; 2], Vec3) {
    let (dx, dy) = (w.b[0] - w.a[0], w.b[1] - w.a[1]);
    let len = dx.phypot(dy);
    let rel = |v: Vec3| (v.x - w.a[0], v.y - w.a[1]);
    let u = if len > 1e-9 { (dx / len, dy / len) } else { (1.0, 0.0) };
    let (cx, cy) = rel(cg);
    let side = if cx * -u.1 + cy * u.0 < 0.0 { -1.0 } else { 1.0 };
    let n = (-u.1 * side, u.0 * side);
    let along = |v: Vec3| rel(v).0 * u.0 + rel(v).1 * u.1;
    let across = |v: Vec3| rel(v).0 * n.0 + rel(v).1 * n.1;
    let foot = |t: f64| [w.a[0] + u.0 * t, w.a[1] + u.1 * t];
    let (sp, sq) = (along(p), along(q));
    let on_axis = |t: f64| if (sq - sp).abs() > 1e-12 { p + (q - p) * ((t - sp) / (sq - sp)).clamp(0.0, 1.0) } else { p };
    let mut best: Option<(f64, Vec3, [f64; 2], Vec3)> = None;
    let mut consider = |c: (f64, Vec3, [f64; 2], Vec3)| {
        if best.is_none_or(|b| c.0 < b.0) {
            best = Some(c);
        }
    };
    let (lo, hi) = (sp.min(sq).max(0.0), sp.max(sq).min(len));
    if lo <= hi && len > 1e-9 {
        let ends = if (sq - sp).abs() > 1e-12 { [on_axis(lo), on_axis(hi)] } else { [p, q] };
        for x in ends {
            consider((across(x), x, foot(along(x).clamp(0.0, len)), Vec3::new(n.0, n.1, 0.0)));
        }
    }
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

pub fn wall_forces(shape: &ContactShape, car: &BodyState, walls: &[Wall], ids: &[u32], params: &ContactParams, out: &mut Vec<Contact>) {
    for &i in ids {
        let w = &walls[i as usize];
        let from = out.len();
        for c in &shape.capsules {
            let (p, q) = (car.world(c.a), car.world(c.b));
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

    fn distance2(&self, x: f64, y: f64) -> f64 {
        let (px, py) = (x - self.a[0], y - self.a[1]);
        let t = ((px * self.d[0] + py * self.d[1]) * self.inv_len2).clamp(0.0, 1.0);
        let (ex, ey) = (px - self.d[0] * t, py - self.d[1] * t);
        ex * ex + ey * ey
    }
}

#[derive(Debug, Clone, Default)]
pub struct WallMap {
    pub walls: Vec<Wall>,
    spans: Vec<Span>,
    min: [f64; 2],
    dims: [usize; 2],
    starts: Vec<u32>,
    items: Vec<u32>,
    max_half: f64,
}

impl WallMap {
    const CELL: f64 = 8.0;
    const SLACK: f64 = 0.01;

    pub fn new(walls: Vec<Wall>) -> Self {
        let cell = Self::CELL;
        let spans: Vec<Span> = walls.iter().map(Span::of).collect();
        let max_half = walls.iter().map(|w| w.half_thickness).fold(0.0, f64::max);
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
        for (i, b) in boxes.iter().enumerate() {
            for c in cells_of(b) {
                items[fill[c] as usize] = i as u32;
                fill[c] += 1;
            }
        }
        Self { walls, spans, min, dims, starts, items, max_half }
    }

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
        if cells > 1 && ids.len() > 1 {
            ids.sort_unstable();
            ids.dedup();
        }
    }

    pub fn forces(&self, shape: &ContactShape, car: &BodyState, params: &ContactParams, ids: &mut Vec<u32>, out: &mut Vec<Contact>) {
        self.near(car.position, shape.reach, ids);
        if ids.is_empty() {
            return;
        }
        wall_forces(shape, car, &self.walls, ids, params, out);
    }
}

pub const BEND_FROM: f64 = 60_000.0;
const BEND_RATE: f64 = 0.3;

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

    fn car(x: f64, y: f64, yaw: f64, speed: f64) -> Car {
        let mut c = Car::new(def());
        c.place(x, y, yaw);
        for _ in 0..1500 {
            c.step(&Controls::default(), 1e-3);
        }
        c.state.velocity = Vec3::new(yaw.pcos(), yaw.psin(), 0.0) * speed;
        c
    }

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
        for (i, c) in s.capsules[..4].iter().enumerate() {
            assert_eq!(c.part, Part::Wheel(i));
        }
        let w = s.capsules[0];
        assert!(w.a.y > 0.6 && (w.b.x - w.a.x) > 0.25);
        let arm = s.capsules.iter().find(|c| c.part == Part::Arm(0)).unwrap();
        assert!(arm.a.y < 0.2 && (arm.b.y - (w.a.y - w.r)).abs() < 1e-9 && arm.a.z == w.a.z);
    }

    fn wall_across(x: f64, half: f64, k: f64, c: f64, unload: f64) -> WallMap {
        WallMap::new(vec![Wall { a: [x, -20.0], b: [x, 20.0], bottom: -1.0, top: 1.0, half_thickness: half, stiffness: k, damping: c, friction: 0.4, unload }])
    }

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

    #[test]
    fn a_wall_pushes_back_the_way_the_car_came() {
        let shape = ContactShape::new(&def());
        let params = ContactParams::default();
        let fence = |a: [f64; 2], b: [f64; 2]| Wall { a, b, bottom: -1.0, top: 1.0, half_thickness: 0.05, stiffness: 1.5e5, damping: 5.0e3, friction: 0.5, unload: 0.2 };
        let at = BodyState { position: Vec3::ZERO, ..BodyState::default() };
        let (fl, nose) = (shape.capsules[0], shape.capsules.iter().rfind(|c| c.part == Part::Nose).unwrap());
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
        let x = nose.b.x - 0.05;
        let mut on = Vec::new();
        wall_forces(&shape, &at, &[fence([x, -10.0], [x, 10.0])], &[0], &params, &mut on);
        let tip = on.iter().find(|c| c.part_a == Part::Nose).unwrap();
        assert!(tip.normal.x < -0.99, "{tip:?}");
    }

    #[test]
    fn hard_hits_leave_no_part_of_the_car_through_a_barrier() {
        let shape = ContactShape::new(&def());
        let params = ContactParams::default();
        for (half, k, c, mu, unload) in [(0.15, 1.0e6, 4.0e3, 0.35, 0.15), (0.05, 1.5e5, 5.0e3, 0.5, 0.2)] {
            let walls = WallMap::new(vec![Wall { a: [-100.0, 4.0], b: [100.0, 4.0], bottom: -1.0, top: 1.0, half_thickness: half, stiffness: k, damping: c, friction: mu, unload }]);
            for heading in [0.0f64, 90.0] {
                for speed in [25.0, 40.0] {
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

    #[test]
    fn a_hard_wheel_hit_bends_the_toe() {
        let shape = ContactShape::new(&def());
        let params = ContactParams::default();
        let run = |damage: bool, speed: f64| {
            let mut c = car(0.0, 0.0, 0.0, speed);
            c.set_damage(damage);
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
