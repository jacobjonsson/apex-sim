#![deny(clippy::disallowed_types)]

use apex_core::fmath::PortableMath;
use crate::suspension::CornerPose;
use apex_core::math::{Quat, Vec3};
use serde::Deserialize;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KingpinGeometry {
    pub caster: f64,
    pub kpi: f64,
    pub trail: f64,
    pub scrub: f64,
}

impl KingpinGeometry {
    pub fn moved(&self, left: bool, camber: f64, radius: f64, pose: &CornerPose) -> Self {
        let side = if left { 1.0 } else { -1.0 };
        let q = Quat::from_axis_angle(Vec3::Y, pose.pitch) * Quat::from_axis_angle(Vec3::X, -pose.camber);
        let e = q.rotate(Vec3::new(-self.caster.ptan(), -side * self.kpi.ptan(), 1.0));
        let p = pose.contact + q.rotate(Vec3::new(self.trail, -side * self.scrub, 0.0));
        let (sg, cg) = camber.psin_cos();
        let centre = pose.contact + q.rotate(Vec3::new(0.0, sg, cg) * radius);
        let g = camber + pose.camber;
        let lowest = centre - Vec3::new(0.0, g.psin(), g.pcos()) * radius;
        let ground = p + e * ((lowest.z - p.z) / e.z);
        Self {
            caster: (-e.x).patan2(e.z),
            kpi: (-side * e.y).patan2(e.z),
            trail: ground.x - lowest.x,
            scrub: -side * (ground.y - lowest.y),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KingpinAxis {
    e: Vec3,
    p: Vec3,
    centre: Vec3,
    spin: Vec3,
    radius: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteeredWheel {
    pub delta: f64,
    pub heading: f64,
    pub camber: f64,
    pub contact: Vec3,
    pub spin: Vec3,
    pub centre: Vec3,
    pub radius: f64,
}

impl SteeredWheel {
    pub fn on_ground(mut self, normal: Vec3) -> Self {
        let down = -(normal - self.spin * self.spin.dot(normal)).try_normalize().unwrap_or(Vec3::Z);
        self.contact = self.centre + down * self.radius;
        self
    }

    pub fn heading_rate(&self, omega: Vec3) -> f64 {
        heading_change(self.spin, omega.cross(self.spin))
    }
}

fn heading_change(a: Vec3, da: Vec3) -> f64 {
    (a.x * da.y - da.x * a.y) / (a.x * a.x + a.y * a.y)
}

fn rotate(v: Vec3, e: Vec3, angle: f64) -> Vec3 {
    let (s, c) = angle.psin_cos();
    v * c + e.cross(v) * s + e * (e.dot(v) * (1.0 - c))
}

impl KingpinAxis {
    pub fn new(g: &KingpinGeometry, left: bool, camber: f64, radius: f64) -> Self {
        let side = if left { 1.0 } else { -1.0 };
        let e = Vec3::new(-g.caster.ptan(), -side * g.kpi.ptan(), 1.0).try_normalize().unwrap_or(Vec3::Z);
        let (sg, cg) = camber.psin_cos();
        Self {
            e,
            p: Vec3::new(g.trail, -side * g.scrub, 0.0),
            centre: Vec3::new(0.0, sg, cg) * radius,
            spin: Vec3::new(0.0, cg, -sg),
            radius,
        }
    }

    pub fn through(point: Vec3, direction: Vec3, centre: Vec3, spin: Vec3, radius: f64) -> Self {
        Self { e: direction, p: point, centre, spin, radius }
    }

    pub fn axis(&self) -> Vec3 {
        self.e
    }

    pub fn steer(&self, delta: f64) -> SteeredWheel {
        let spin = rotate(self.spin, self.e, delta);
        let centre = self.p + rotate(self.centre - self.p, self.e, delta);
        let down = -(Vec3::Z - spin * spin.z).try_normalize().unwrap_or(Vec3::Z);
        SteeredWheel {
            delta,
            heading: (-spin.x).patan2(spin.y),
            camber: (-spin.z).clamp(-1.0, 1.0).pasin(),
            contact: centre + down * self.radius,
            spin,
            centre,
            radius: self.radius,
        }
    }

    fn heading_rate(&self, delta: f64) -> f64 {
        let a = rotate(self.spin, self.e, delta);
        heading_change(a, self.e.cross(a))
    }

    pub fn patch_velocity(&self, w: &SteeredWheel) -> Vec3 {
        self.e.cross(w.contact - self.p)
    }

    pub fn solve(&self, heading: f64) -> (f64, f64) {
        let mut delta = heading / self.e.z;
        for _ in 0..4 {
            delta += (heading - self.steer(delta).heading) / self.heading_rate(delta);
        }
        (delta, 1.0 / self.heading_rate(delta))
    }

    pub fn drive_lever(&self, w: &SteeredWheel) -> f64 {
        self.e.dot(w.spin)
    }

    pub fn shaft_lever(&self, w: &SteeredWheel, left: bool, shaft: &HalfShaft) -> ShaftLever {
        let outward = if left { w.spin } else { -w.spin };
        let outer = w.centre - outward * shaft.outer_inboard;
        let run = outer - shaft.inner;
        let length = run.length();
        let u = run / length;
        let a = if left { u } else { -u };
        let (h, d) = (w.spin, Vec3::Y);
        let hub = (a + h) / (1.0 + a.dot(h));
        let diff = (a + d) / (1.0 + a.dot(d));
        let force = (diff - hub).cross(u) / length;
        ShaftLever {
            lever: self.e.dot(hub + (outer - self.p).cross(force)),
            inner_angle: a.dot(d).clamp(-1.0, 1.0).pacos(),
            outer_angle: a.dot(h).clamp(-1.0, 1.0).pacos(),
            length,
        }
    }

    pub fn moment(&self, w: &SteeredWheel, fx: f64, fy: f64, fz: f64, mz: f64) -> f64 {
        let (s, c) = w.heading.psin_cos();
        let force = Vec3::new(c, s, 0.0) * fx + Vec3::new(-s, c, 0.0) * fy + Vec3::Z * fz;
        self.moment_of(w, force, Vec3::Z, mz)
    }

    pub fn moment_of(&self, w: &SteeredWheel, force: Vec3, normal: Vec3, mz: f64) -> f64 {
        self.e.dot((w.contact - self.p).cross(force)) + self.e.dot(normal) * mz
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HalfShaft {
    pub inner: Vec3,
    pub outer_inboard: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ShaftLever {
    pub lever: f64,
    pub inner_angle: f64,
    pub outer_angle: f64,
    pub length: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ColumnParams {
    pub inertia: f64,
    pub friction: f64,
    pub damping: f64,
    pub friction_speed: f64,
}

impl ColumnParams {
    pub fn torque(&self, omega: f64) -> f64 {
        -(self.friction * (omega / self.friction_speed).ptanh() + self.damping * omega)
    }

    pub fn validate(&self) -> Result<(), String> {
        if !(self.inertia >= 0.0 && self.friction >= 0.0 && self.damping >= 0.0) {
            return Err("steering.column: inertia, friction and damping must be >= 0".into());
        }
        if self.friction_speed.is_nan() || self.friction_speed <= 0.0 {
            return Err("steering.column.friction_speed must be > 0".into());
        }
        Ok(())
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SteeringStiffness {
    #[serde(default)]
    pub column: Option<f64>,
    #[serde(default)]
    pub rack: Option<f64>,
    #[serde(default)]
    pub tie_rod: Option<f64>,
}

impl SteeringStiffness {
    pub fn compliance(&self, per_rad: f64) -> (f64, f64) {
        let shared = self.rack.map_or(0.0, |k| 1.0 / k) + self.column.map_or(0.0, |k| per_rad * per_rad / k);
        (shared, self.tie_rod.map_or(0.0, |k| 1.0 / k))
    }

    pub fn column_compliance(&self, per_rad: f64) -> f64 {
        self.column.map_or(0.0, |k| per_rad * per_rad / k)
    }

    pub fn is_rigid(&self) -> bool {
        self.column.is_none() && self.rack.is_none() && self.tie_rod.is_none()
    }

    pub fn validate(&self) -> Result<(), String> {
        for (name, k) in [("column", self.column), ("rack", self.rack), ("tie_rod", self.tie_rod)] {
            if k.is_some_and(|k| k.is_nan() || k <= 0.0) {
                return Err(format!("steering.stiffness.{name} must be > 0"));
            }
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AssistParams {
    pub speeds_kmh: Vec<f64>,
    pub driver_torque: Vec<f64>,
    pub assist: Vec<Vec<f64>>,
    pub max_torque: f64,
    pub bandwidth_hz: f64,
    #[serde(default)]
    pub inertia: f64,
    #[serde(default)]
    pub friction: f64,
    #[serde(default)]
    pub damping: f64,
}

impl AssistParams {
    pub fn validate(&self) -> Result<(), String> {
        let rising = |v: &[f64]| v.windows(2).all(|w| w[1] > w[0]) && v.iter().all(|x| x.is_finite());
        if self.speeds_kmh.is_empty() || !rising(&self.speeds_kmh) {
            return Err("steering.assist.speeds_kmh: at least one, rising".into());
        }
        if self.driver_torque.len() < 2 || self.driver_torque[0] != 0.0 || !rising(&self.driver_torque) {
            return Err("steering.assist.driver_torque: at least two, from 0, rising".into());
        }
        if self.assist.len() != self.speeds_kmh.len() {
            return Err("steering.assist.assist: one row per speed".into());
        }
        for row in &self.assist {
            let ok = row.len() == self.driver_torque.len()
                && row[0] == 0.0
                && row.windows(2).all(|w| w[1] >= w[0])
                && row.iter().all(|x| x.is_finite());
            if !ok {
                return Err("steering.assist.assist: each row one value per driver torque, from 0, never falling".into());
            }
        }
        if self.max_torque.is_nan() || self.max_torque <= 0.0 || self.bandwidth_hz.is_nan() || self.bandwidth_hz <= 0.0 {
            return Err("steering.assist: max_torque and bandwidth_hz must be > 0".into());
        }
        if !(self.inertia >= 0.0 && self.friction >= 0.0 && self.damping >= 0.0) {
            return Err("steering.assist: inertia, friction and damping must be >= 0".into());
        }
        Ok(())
    }

    fn curve(&self, speed: f64) -> impl Fn(usize) -> f64 + '_ {
        let kmh = speed.abs() * 3.6;
        let s = &self.speeds_kmh;
        let k = s.partition_point(|&x| x <= kmh);
        let (lo, hi) = (k.max(1) - 1, k.min(s.len() - 1));
        let w = if k == 0 || k == s.len() { None } else { Some((kmh - s[k - 1]) / (s[k] - s[k - 1])) };
        move |j| {
            let a = self.assist[lo][j];
            match w {
                Some(w) => a + w * (self.assist[hi][j] - a),
                None => a,
            }
        }
    }

    pub fn boost(&self, driver: f64, speed: f64) -> f64 {
        let (g, c) = (&self.driver_torque, self.curve(speed));
        let td = driver.abs();
        let n = g.len() - 1;
        let j = g.partition_point(|&x| x <= td).clamp(1, n);
        let a = c(j - 1) + (td - g[j - 1]) * (c(j) - c(j - 1)) / (g[j] - g[j - 1]);
        driver.signum() * a.min(self.max_torque)
    }

    pub fn split(&self, rack: f64, speed: f64) -> f64 {
        self.solve(rack, speed).0
    }

    fn solve(&self, rack: f64, speed: f64) -> (f64, f64) {
        let (g, c) = (&self.driver_torque, self.curve(speed));
        let r = rack.abs();
        let h = |j: usize| g[j] + c(j);
        let n = g.len() - 1;
        let j = (1..=n).find(|&j| h(j) > r).unwrap_or(n);
        let td = g[j - 1] + (r - h(j - 1)) * (g[j] - g[j - 1]) / (h(j) - h(j - 1));
        let assist = r - td;
        if assist >= self.max_torque {
            return (rack.signum() * self.max_torque, 0.0);
        }
        (rack.signum() * assist.max(0.0), (c(j) - c(j - 1)) / (g[j] - g[j - 1]))
    }

    pub fn step(&self, state: &mut Option<f64>, rack: f64, speed: f64, dt: f64) -> f64 {
        let (target, gain) = self.solve(rack, speed);
        let a = match *state {
            None => target,
            Some(a) => target + (a - target) * (-dt * std::f64::consts::TAU * self.bandwidth_hz * (1.0 + gain)).pexp(),
        };
        let a = if rack >= 0.0 { a.clamp(0.0, rack) } else { a.clamp(rack, 0.0) };
        *state = Some(a);
        a
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Rack {
    pub per_rad: f64,
    pub lock: f64,
    pub progressive: Option<ProgressiveRack>,
}

impl Rack {
    pub fn position(&self, angle: f64) -> f64 {
        let a = angle.clamp(-self.lock, self.lock);
        self.progressive.as_ref().map_or(a, |p| p.travel(a)) * self.per_rad
    }

    pub fn rate(&self, angle: f64) -> f64 {
        self.progressive.as_ref().map_or(1.0, |p| p.gain(angle.clamp(-self.lock, self.lock))) * self.per_rad
    }
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProgressiveRack {
    pub steering_wheel_deg: Vec<f64>,
    pub ratio: Vec<f64>,
}

impl ProgressiveRack {
    pub fn validate(&self, on_centre: f64) -> Result<(), String> {
        let (a, r) = (&self.steering_wheel_deg, &self.ratio);
        if a.len() < 2 || a.len() != r.len() {
            return Err("progressive: steering_wheel_deg and ratio need the same length, at least 2".into());
        }
        if a[0] != 0.0 || a.windows(2).any(|w| w[1].is_nan() || w[1] <= w[0]) {
            return Err("progressive: steering_wheel_deg must start at 0 and rise".into());
        }
        if r.iter().any(|&x| x.is_nan() || x <= 0.0) {
            return Err("progressive: ratio must be > 0".into());
        }
        if (r[0] / on_centre - 1.0).abs() > 1e-9 {
            return Err(format!("progressive: the first ratio ({}) must be [steering] ratio ({on_centre})", r[0]));
        }
        Ok(())
    }

    pub fn gain(&self, angle: f64) -> f64 {
        let a = angle.abs().to_degrees();
        let (x, r) = (&self.steering_wheel_deg, &self.ratio);
        let n = x.len();
        if a >= x[n - 1] {
            return r[0] / r[n - 1];
        }
        let k = x.partition_point(|&p| p <= a) - 1;
        let (g0, g1) = (r[0] / r[k], r[0] / r[k + 1]);
        g0 + (g1 - g0) * (a - x[k]) / (x[k + 1] - x[k])
    }

    fn segments(&self) -> impl Iterator<Item = (f64, f64, f64, f64)> + '_ {
        let (x, r) = (&self.steering_wheel_deg, &self.ratio);
        let n = x.len();
        let mut at = 0.0;
        (0..n).map(move |k| {
            let (a0, g0) = (x[k].to_radians(), r[0] / r[k]);
            let slope = if k + 1 < n { (r[0] / r[k + 1] - g0) / (x[k + 1].to_radians() - a0) } else { 0.0 };
            let seg = (a0, g0, slope, at);
            if k + 1 < n {
                let h = x[k + 1].to_radians() - a0;
                at += g0 * h + 0.5 * slope * h * h;
            }
            seg
        })
    }

    pub fn travel(&self, angle: f64) -> f64 {
        let a = angle.abs();
        let (a0, g0, slope, at) = self.segments().take_while(|s| s.0 <= a).last().unwrap_or((0.0, 1.0, 0.0, 0.0));
        let u = a - a0;
        (at + g0 * u + 0.5 * slope * u * u).copysign(angle)
    }

    pub fn angle(&self, travel: f64) -> f64 {
        let t = travel.abs();
        let (a0, g0, slope, at) = self.segments().take_while(|s| s.3 <= t).last().unwrap_or((0.0, 1.0, 0.0, 0.0));
        let c = t - at;
        let u = 2.0 * c / (g0 + (g0 * g0 + 2.0 * slope * c).max(0.0).sqrt());
        (a0 + u).copysign(travel)
    }
}

pub fn ackermann_fraction(inner: f64, outer: f64, wheelbase: f64, track: f64) -> f64 {
    wheelbase * (1.0 / outer.ptan() - 1.0 / inner.ptan()) / track
}

#[cfg(test)]
pub(crate) mod tests {

    #[test]
    fn progressive_rack_is_its_pitch_integrated() {
        let p = ProgressiveRack { steering_wheel_deg: vec![0.0, 40.0, 220.0], ratio: vec![14.0, 14.0, 11.0] };
        assert!(p.validate(14.0).is_ok());
        assert_eq!((p.gain(0.0), p.gain(0.5f64.to_radians())), (1.0, 1.0));
        assert!((p.gain(300f64.to_radians()) - 14.0 / 11.0).abs() < 1e-12);
        assert!((p.gain(130f64.to_radians()) - 0.5 * (1.0 + 14.0 / 11.0)).abs() < 1e-12);
        let h = 1e-6;
        for deg in [0.0, 20.0, 40.0, 41.0, 100.0, 219.0, 221.0, 380.0, 700.0] {
            let a = f64::to_radians(deg);
            let fd = (p.travel(a + h) - p.travel(a - h)) / (2.0 * h);
            assert!((fd - p.gain(a)).abs() < 1e-6, "{deg} deg: slope {fd} vs pitch {}", p.gain(a));
            assert_eq!(p.travel(-a), -p.travel(a));
            assert!((p.angle(p.travel(a)) - a).abs() < 1e-12, "{deg} deg");
            assert!((p.angle(-p.travel(a)) + a).abs() < 1e-12, "-{deg} deg");
        }
        let k = 14.0 / 11.0;
        assert!((p.travel(380f64.to_radians()).to_degrees() - (40.0 + 90.0 * (1.0 + k) + 160.0 * k)).abs() < 1e-9);
        for (a, r) in [
            (vec![0.0], vec![14.0]),
            (vec![0.0, 40.0], vec![14.0]),
            (vec![10.0, 40.0], vec![14.0, 12.0]),
            (vec![0.0, 40.0, 40.0], vec![14.0, 12.0, 11.0]),
            (vec![0.0, 40.0], vec![14.0, 0.0]),
            (vec![0.0, 40.0], vec![13.0, 12.0]),
        ] {
            assert!(ProgressiveRack { steering_wheel_deg: a.clone(), ratio: r.clone() }.validate(14.0).is_err(), "{a:?} {r:?}");
        }
    }

    #[test]
    fn drive_torque_acts_at_the_wheel_centre() {
        let g = KingpinGeometry { caster: 7f64.to_radians(), kpi: 9f64.to_radians(), trail: 0.02, scrub: 0.025 };
        for left in [true, false] {
            let axis = KingpinAxis::new(&g, left, -1.5f64.to_radians(), 0.27);
            for steer in [0.0, 0.2, -0.3] {
                let (delta, _) = axis.solve(steer);
                let w = axis.steer(delta);
                let (fx, r) = (1200.0, axis.radius);
                let centre = axis.p + rotate(axis.centre - axis.p, axis.e, delta);
                let (s, c) = w.heading.psin_cos();
                let at_centre = axis.e.dot((centre - axis.p).cross(Vec3::new(c, s, 0.0) * fx));
                let total = axis.moment(&w, fx, 0.0, 0.0, 0.0) + fx * r * axis.drive_lever(&w);
                assert!((total - at_centre).abs() < 1e-9, "left {left} steer {steer}: {total} vs {at_centre}");
                assert!(if left { total < 0.0 } else { total > 0.0 }, "left {left}: {total}");
            }
        }
    }
    use super::*;

    const R: f64 = 0.26;

    fn reflect(v: Vec3, n: Vec3) -> Vec3 {
        let n = n.try_normalize().unwrap();
        v - n * (2.0 * v.dot(n))
    }

    fn shaft_for(left: bool, inner: [f64; 3]) -> HalfShaft {
        let side = if left { 1.0 } else { -1.0 };
        HalfShaft { inner: Vec3::new(inner[0], -side * inner[1], inner[2]), outer_inboard: 0.04 }
    }

    #[test]
    fn a_straight_shaft_gives_the_drive_lever() {
        for left in [true, false] {
            let axis = KingpinAxis::new(&vertical_through_patch(), left, 0.0, R);
            let w = axis.steer(0.0);
            let s = axis.shaft_lever(&w, left, &shaft_for(left, [0.0, 0.5, R]));
            assert_eq!(s.lever, axis.drive_lever(&w));
            assert_eq!((s.inner_angle, s.outer_angle), (0.0, 0.0));
            assert!((s.length - 0.46).abs() < 1e-12, "{s:?}");
        }
    }

    #[test]
    fn the_shaft_lever_is_the_virtual_work_of_the_joints() {
        let g = geometry();
        for left in [true, false] {
            let side = if left { 1.0 } else { -1.0 };
            let axis = KingpinAxis::new(&g, left, side * -0.02, R);
            for inner in [[0.0, 0.40, R + 0.05], [0.03, 0.70, R - 0.04], [-0.02, 0.30, R + 0.12]] {
                let shaft = shaft_for(left, inner);
                let hub_frame = |delta: f64| {
                    let w = axis.steer(delta);
                    let outer = w.centre - (if left { w.spin } else { -w.spin }) * shaft.outer_inboard;
                    let u = (outer - shaft.inner).try_normalize().unwrap();
                    let a = if left { u } else { -u };
                    let (n1, n2) = (a + Vec3::Y, a + w.spin);
                    [Vec3::X, Vec3::Y, Vec3::Z].map(|c| reflect(reflect(c, n1), n2))
                };
                let at0 = hub_frame(0.0);
                let h0 = axis.steer(0.0).spin;
                let phi = |delta: f64| {
                    let f = hub_frame(delta);
                    let apply = |v: Vec3| rotate(f[0] * at0[0].dot(v) + f[1] * at0[1].dot(v) + f[2] * at0[2].dot(v), axis.e, -delta);
                    let q = apply(h0);
                    assert!((q - h0).length() < 1e-9, "the hub's spin axis must follow the steer: {q:?} vs {h0:?}");
                    let v = h0.cross(Vec3::X).try_normalize().unwrap();
                    let w = apply(v);
                    h0.dot(v.cross(w)).patan2(v.dot(w))
                };
                for delta in [0.0, 0.25, -0.35] {
                    let h = 1e-5;
                    let work = -(phi(delta + h) - phi(delta - h)) / (2.0 * h);
                    let s = axis.shaft_lever(&axis.steer(delta), left, &shaft);
                    assert!((s.lever - work).abs() < 1e-6, "left {left} {inner:?} delta {delta}: lever {} vs work {work}", s.lever);
                }
            }
        }
    }

    #[test]
    fn unequal_shafts_steer_on_power() {
        let g = geometry();
        let lever = |inner: [[f64; 3]; 2]| -> f64 {
            [true, false]
                .iter()
                .zip(inner)
                .map(|(&left, inner)| {
                    let axis = KingpinAxis::new(&g, left, if left { -0.02 } else { 0.02 }, R);
                    axis.shaft_lever(&axis.steer(0.0), left, &shaft_for(left, inner)).lever
                })
                .sum()
        };
        let equal = lever([[0.0, 0.55, R + 0.04], [0.0, 0.55, R + 0.04]]);
        assert!(equal.abs() < 1e-12, "{equal}");
        let unequal = lever([[0.0, 0.40, R + 0.04], [0.0, 0.70, R + 0.04]]);
        assert!(unequal.abs() > 1e-3, "{unequal}");
    }

    fn geometry() -> KingpinGeometry {
        KingpinGeometry { caster: 7f64.to_radians(), kpi: 9f64.to_radians(), trail: 0.02, scrub: 0.025 }
    }

    fn vertical_through_patch() -> KingpinGeometry {
        KingpinGeometry { caster: 0.0, kpi: 0.0, trail: 0.0, scrub: 0.0 }
    }

    #[test]
    fn zero_steer_is_the_design_wheel() {
        for left in [true, false] {
            let k = KingpinAxis::new(&geometry(), left, if left { -0.02 } else { 0.02 }, R);
            let w = k.steer(0.0);
            assert!(w.contact.length() < 1e-12, "{:?}", w.contact);
            assert!(w.heading.abs() < 1e-12);
            assert!((w.camber - if left { -0.02 } else { 0.02 }).abs() < 1e-12);
        }
    }

    #[test]
    fn solve_hits_the_heading() {
        let k = KingpinAxis::new(&geometry(), true, -0.02, R);
        for heading in [-0.45, -0.1, 0.0, 0.05, 0.3, 0.45] {
            let (delta, rate) = k.solve(heading);
            assert!((k.steer(delta).heading - heading).abs() < 1e-12);
            assert!(rate > 1.0 && rate < 1.05, "d delta / d heading {rate}");
        }
    }

    #[test]
    fn vertical_axis_through_the_patch_gives_back_mz() {
        let k = KingpinAxis::new(&vertical_through_patch(), true, 0.0, R);
        let w = k.steer(0.3);
        assert!((k.moment(&w, 500.0, 2000.0, 3000.0, -40.0) + 40.0).abs() < 1e-9);
    }

    #[test]
    fn trail_alone_is_the_old_fy_times_trail() {
        let g = KingpinGeometry { trail: 0.02, ..vertical_through_patch() };
        let k = KingpinAxis::new(&g, true, 0.0, R);
        let m = k.moment(&k.steer(0.0), 0.0, 2000.0, 3000.0, -30.0);
        assert!((m - (-30.0 - 2000.0 * 0.02)).abs() < 1e-9, "{m}");
    }

    #[test]
    fn braking_with_positive_scrub_toes_the_wheel_out() {
        let g = KingpinGeometry { scrub: 0.025, ..vertical_through_patch() };
        for left in [true, false] {
            let k = KingpinAxis::new(&g, left, 0.0, R);
            let m = k.moment(&k.steer(0.0), -3000.0, 0.0, 0.0, 0.0);
            assert!((m - if left { 75.0 } else { -75.0 }).abs() < 1e-9, "{m}");
        }
    }

    #[test]
    fn vertical_load_moment_is_the_work_of_lifting_the_car() {
        for left in [true, false] {
            let k = KingpinAxis::new(&geometry(), left, if left { -0.026 } else { 0.026 }, R);
            for delta in [-0.4, -0.1, 0.0, 0.2, 0.45] {
                let h = 1e-6;
                let dz = (k.steer(delta + h).contact.z - k.steer(delta - h).contact.z) / (2.0 * h);
                let m = k.moment(&k.steer(delta), 0.0, 0.0, 1100.0, 0.0);
                assert!((m - 1100.0 * dz).abs() < 1e-5, "delta {delta}: {m} vs {}", 1100.0 * dz);
            }
        }
    }

    #[test]
    fn kpi_centres_the_steering_under_load() {
        let (l, r) = (KingpinAxis::new(&geometry(), true, 0.0, R), KingpinAxis::new(&geometry(), false, 0.0, R));
        let total = |heading: f64| {
            let (dl, _) = l.solve(heading);
            let (dr, _) = r.solve(heading);
            l.moment(&l.steer(dl), 0.0, 0.0, 1100.0, 0.0) + r.moment(&r.steer(dr), 0.0, 0.0, 1100.0, 0.0)
        };
        assert!(total(0.0).abs() < 1e-9);
        let (small, large) = (total(0.1), total(0.4));
        assert!(small < 0.0 && large < 2.0 * small, "{small} {large}");
        assert!(total(-0.4) > 0.0);
        let g = KingpinGeometry { caster: 0.0, trail: 0.0, ..geometry() };
        let (l, r) = (KingpinAxis::new(&g, true, 0.0, R), KingpinAxis::new(&g, false, 0.0, R));
        let m = l.moment(&l.steer(0.1), 0.0, 0.0, 1100.0, 0.0) + r.moment(&r.steer(0.1), 0.0, 0.0, 1100.0, 0.0);
        let estimate = -2.0 * 1100.0 * (g.scrub + R * g.kpi.ptan()) * g.kpi.psin() * 0.1f64.psin();
        assert!((m / estimate - 1.0).abs() < 0.05, "{m} vs {estimate}");
        assert!(small < 0.0 && small > m, "{small} vs KPI alone {m}");
        let g = KingpinGeometry { kpi: 0.0, scrub: 0.0, ..geometry() };
        let (l, r) = (KingpinAxis::new(&g, true, 0.0, R), KingpinAxis::new(&g, false, 0.0, R));
        let c = l.moment(&l.steer(0.1), 0.0, 0.0, 1100.0, 0.0) + r.moment(&r.steer(0.1), 0.0, 0.0, 1100.0, 0.0);
        assert!(c > 0.0 && c < -m, "caster alone {c}, KPI alone {m}");
    }

    #[test]
    fn contact_point_swings_rigidly_with_the_wheel() {
        for left in [true, false] {
            let k = KingpinAxis::new(&geometry(), left, if left { -0.026 } else { 0.026 }, R);
            let hub0 = k.centre - k.p;
            for delta in [-0.8, -0.45, -0.1, 0.0, 0.2, 0.45, 0.8] {
                let w = k.steer(delta);
                let hub = k.p + rotate(hub0, k.e, delta);
                assert!(((hub - k.p).length() - hub0.length()).abs() < 1e-12);
                assert!(((hub - k.p).dot(k.e) - hub0.dot(k.e)).abs() < 1e-12);
                assert!((w.spin.dot(k.e) - k.spin.dot(k.e)).abs() < 1e-12);
                let r = w.contact - hub;
                assert!(r.dot(w.spin).abs() < 1e-12 && (r.length() - R).abs() < 1e-12, "{r:?}");
                assert!(w.spin.cross(r).z.abs() < 1e-12, "the rim is not lowest at C");
                let h = 1e-6;
                let dc = (k.steer(delta + h).contact - k.steer(delta - h).contact) / (2.0 * h);
                let v = k.patch_velocity(&w);
                let (s, c) = w.heading.psin_cos();
                let across = Vec3::new(-s, c, 0.0);
                assert!((v.z - dc.z).abs() < 1e-8 && (v.dot(across) - dc.dot(across)).abs() < 1e-8, "{v:?} vs {dc:?}");
            }
        }
    }

    #[test]
    fn contact_height_matches_the_closed_forms() {
        let (kpi, caster, s, t) = (9f64.to_radians(), 7f64.to_radians(), 0.025, 0.02);
        for left in [true, false] {
            let k = KingpinAxis::new(&KingpinGeometry { kpi, scrub: s, ..vertical_through_patch() }, left, 0.0, R);
            let a = R * kpi.pcos() - s * kpi.psin();
            let c = KingpinAxis::new(&KingpinGeometry { caster, trail: t, ..vertical_through_patch() }, left, 0.0, R);
            let b = R * caster.pcos() + t * caster.psin();
            for delta in [-0.8, -0.44, -0.2, 0.1, 0.44, 0.8] {
                let lean = kpi.psin() * kpi.pcos() * (1.0 - delta.pcos());
                let z = a * kpi.pcos() + (R - a * kpi.pcos()) * delta.pcos() - R * (1.0 - lean * lean).sqrt();
                assert!((k.steer(delta).contact.z - z).abs() < 1e-12, "KPI, delta {delta}");
                assert!(z < 0.0);
                let lean = caster.psin() * delta.psin();
                let z = b * caster.pcos() + (R - b * caster.pcos()) * delta.pcos() - R * (1.0 - lean * lean).sqrt();
                assert!((c.steer(delta).contact.z - z).abs() < 1e-12, "caster, delta {delta}");
            }
        }
        let lock = 25f64.to_radians();
        let k = KingpinAxis::new(&KingpinGeometry { caster: 0.0, trail: 0.0, ..geometry() }, true, 0.0, R);
        assert!((k.steer(lock).contact.z * 1e3 + 0.93).abs() < 0.01, "{:?}", k.steer(lock).contact);
        let k = KingpinAxis::new(&geometry(), true, -0.026, R);
        let (inner, outer) = (k.steer(k.solve(lock).0).contact * 1e3, k.steer(k.solve(-lock).0).contact * 1e3);
        assert!(inner.z < -2.5 && outer.z > 1.0, "{inner:?} {outer:?}");
        assert!(inner.x < -18.0 && outer.x > 25.0, "{inner:?} {outer:?}");
    }

    #[test]
    fn caster_leans_both_wheels_into_the_turn() {
        let g = KingpinGeometry { kpi: 0.0, scrub: 0.0, ..geometry() };
        for left in [true, false] {
            let k = KingpinAxis::new(&g, left, 0.0, R);
            let (delta, _) = k.solve(0.3);
            let gamma = k.steer(delta).camber;
            let estimate = g.caster.psin() * 0.3f64.psin();
            assert!(gamma > 0.0 && (gamma / estimate - 1.0).abs() < 0.05, "{gamma} vs {estimate}");
        }
    }

    fn pose(contact: Vec3, camber: f64, pitch: f64) -> CornerPose {
        CornerPose {
            travel: contact.z,
            contact,
            contact_rate: Vec3::Z,
            camber,
            camber_rate: 0.0,
            steer: 0.0,
            steer_rate: 0.0,
            steer_per_rack: 0.0,
            pitch,
            pitch_rate: 0.0,
            toe_axis: None,
        }
    }

    #[test]
    fn axis_at_ride_height_is_the_car_file_geometry() {
        for left in [true, false] {
            let g = geometry();
            let m = g.moved(left, -0.026, R, &pose(Vec3::ZERO, 0.0, 0.0));
            assert!((m.caster - g.caster).abs() < 1e-12 && (m.kpi - g.kpi).abs() < 1e-12);
            assert!((m.trail - g.trail).abs() < 1e-12 && (m.scrub - g.scrub).abs() < 1e-12, "{m:?}");
        }
    }

    #[test]
    fn axis_follows_the_upright() {
        let g = geometry();
        for (left, side) in [(true, 1.0), (false, -1.0)] {
            let camber = -side * 0.026;
            let shifted = g.moved(left, camber, R, &pose(Vec3::new(0.001, side * 0.002, 0.03), 0.0, 0.0));
            assert!((shifted.trail - g.trail).abs() < 1e-12 && (shifted.scrub - g.scrub).abs() < 1e-12);
            let pitched = g.moved(left, camber, R, &pose(Vec3::ZERO, 0.0, -0.01));
            assert!((pitched.caster - g.caster - 0.01).abs() < 2e-4, "{pitched:?}");
            assert!((pitched.kpi - g.kpi).abs() < 2e-4);
            assert!(pitched.trail > g.trail + 0.002, "{pitched:?}");
            let leaned = g.moved(left, camber, R, &pose(Vec3::ZERO, -side * 0.01, 0.0));
            assert!((leaned.kpi - g.kpi - 0.01).abs() < 2e-4, "{leaned:?}");
            assert!((leaned.caster - g.caster).abs() < 2e-4);
        }
    }

    pub(crate) fn test_assist() -> AssistParams {
        AssistParams {
            speeds_kmh: vec![0.0, 100.0],
            driver_torque: vec![0.0, 0.5, 1.0, 2.0, 4.0],
            assist: vec![vec![0.0, 0.0, 2.0, 12.0, 50.0], vec![0.0, 0.0, 0.5, 3.0, 15.0]],
            max_torque: 60.0,
            bandwidth_hz: 15.0,
            inertia: 0.01,
            friction: 0.2,
            damping: 0.3,
        }
    }

    #[test]
    fn split_solves_the_boost_curve() {
        let a = test_assist();
        assert!(a.validate().is_ok());
        for speed in [0.0, 10.0, 100.0 / 3.6, 50.0] {
            for rack in [0.0, 0.3, 0.5, 0.9, 2.0, 7.5, 20.0, 54.0, 80.0, 200.0] {
                let assist = a.split(rack, speed);
                let driver = rack - assist;
                assert!(assist >= 0.0 && driver >= 0.0, "speed {speed} rack {rack}: {assist}");
                assert!((a.boost(driver, speed) - assist).abs() < 1e-9, "speed {speed} rack {rack}: {assist} vs {}", a.boost(driver, speed));
                assert_eq!(a.split(-rack, speed), -assist);
            }
            assert_eq!(a.split(0.4, speed), 0.0);
        }
        assert_eq!(a.split(200.0, 0.0), 60.0);
        assert!((a.boost(2.0, 50.0 / 3.6) - 7.5).abs() < 1e-12);
        assert!((a.boost(5.0, 0.0) - 60.0f64.min(69.0)).abs() < 1e-12);
        assert!((a.boost(4.5, 100.0 / 3.6) - 18.0).abs() < 1e-12);
    }

    #[test]
    fn assist_stays_inside_the_rack_torque() {
        let a = test_assist();
        let rack = |t: f64| if t < 0.5 { 40.0 * t } else if t < 1.0 { 20.0 } else if t < 1.01 { 20.0 - 3000.0 * (t - 1.0) } else { -10.0 };
        let mut settled = Vec::new();
        for dt in [1e-3, 1.0 / 360.0] {
            let mut state = Some(0.0);
            let mut t = 0.0;
            let mut last = 0.0;
            while t < 1.5 {
                let r = rack(t);
                last = a.step(&mut state, r, 5.0, dt);
                assert!(if r >= 0.0 { (0.0..=r).contains(&last) } else { (r..=0.0).contains(&last) }, "t {t}: rack {r} assist {last}");
                if (0.95..1.0).contains(&t) {
                    assert!((last - a.split(20.0, 5.0)).abs() < 1e-6, "t {t}: {last}");
                }
                t += dt;
            }
            settled.push(last);
        }
        assert!((settled[0] - a.split(-10.0, 5.0)).abs() < 1e-6 && (settled[0] - settled[1]).abs() < 1e-9, "{settled:?}");
        let rise = |rack: f64| {
            let mut state = Some(0.0);
            a.step(&mut state, rack, 0.0, 1e-3);
            a.step(&mut state, rack, 0.0, 1e-3) / a.split(rack, 0.0)
        };
        assert!(rise(30.0) > 0.95 && rise(2.5) < 0.7, "{} {}", rise(30.0), rise(2.5));
    }

    #[test]
    fn assist_tables_are_checked() {
        let bad = [
            AssistParams { speeds_kmh: vec![], assist: vec![], ..test_assist() },
            AssistParams { speeds_kmh: vec![50.0, 0.0], ..test_assist() },
            AssistParams { driver_torque: vec![0.5, 1.0, 2.0, 3.0, 4.0], ..test_assist() },
            AssistParams { assist: vec![vec![0.0, 1.0, 0.5, 2.0, 3.0], vec![0.0; 5]], ..test_assist() },
            AssistParams { assist: vec![vec![0.0; 4], vec![0.0; 5]], ..test_assist() },
            AssistParams { assist: vec![vec![0.0; 5]], ..test_assist() },
            AssistParams { max_torque: 0.0, ..test_assist() },
            AssistParams { bandwidth_hz: f64::NAN, ..test_assist() },
            AssistParams { damping: -0.1, ..test_assist() },
        ];
        for b in bad {
            assert!(b.validate().is_err(), "{b:?}");
        }
    }

    #[test]
    fn column_losses_oppose_motion() {
        let c = ColumnParams { inertia: 0.025, friction: 0.3, damping: 0.2, friction_speed: 0.3 };
        assert_eq!(c.torque(0.0), 0.0);
        assert!(c.torque(1.0) < 0.0 && c.torque(-1.0) > 0.0);
        assert!((c.torque(3.0) + 0.3 + 0.6).abs() < 1e-3);
        assert!(c.torque(0.03).abs() < 0.1 * 0.3 + 0.01);
    }
}
