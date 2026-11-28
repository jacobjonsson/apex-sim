#![deny(clippy::disallowed_types)]

use crate::fmath::PortableMath;
use std::ops::{Add, AddAssign, Div, Mul, Neg, Sub, SubAssign};

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub const ZERO: Self = Self::new(0.0, 0.0, 0.0);
    pub const X: Self = Self::new(1.0, 0.0, 0.0);
    pub const Y: Self = Self::new(0.0, 1.0, 0.0);
    pub const Z: Self = Self::new(0.0, 0.0, 1.0);

    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    pub fn dot(self, o: Self) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    pub fn cross(self, o: Self) -> Self {
        Self::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }

    pub fn length_squared(self) -> f64 {
        self.dot(self)
    }

    pub fn length(self) -> f64 {
        self.length_squared().sqrt()
    }

    pub fn try_normalize(self) -> Option<Self> {
        let len = self.length();
        (len > 1e-300).then(|| self / len)
    }
}

impl Add for Vec3 {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}

impl Sub for Vec3 {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}

impl Neg for Vec3 {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y, -self.z)
    }
}

impl Mul<f64> for Vec3 {
    type Output = Self;
    fn mul(self, s: f64) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }
}

impl Mul<Vec3> for f64 {
    type Output = Vec3;
    fn mul(self, v: Vec3) -> Vec3 {
        v * self
    }
}

impl Div<f64> for Vec3 {
    type Output = Self;
    fn div(self, s: f64) -> Self {
        Self::new(self.x / s, self.y / s, self.z / s)
    }
}

impl AddAssign for Vec3 {
    fn add_assign(&mut self, o: Self) {
        *self = *self + o;
    }
}

impl SubAssign for Vec3 {
    fn sub_assign(&mut self, o: Self) {
        *self = *self - o;
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Mat3 {
    pub rows: [Vec3; 3],
}

impl Mat3 {
    pub const IDENTITY: Self = Self { rows: [Vec3::X, Vec3::Y, Vec3::Z] };

    pub const fn from_rows(r0: Vec3, r1: Vec3, r2: Vec3) -> Self {
        Self { rows: [r0, r1, r2] }
    }

    pub const fn diagonal(d: Vec3) -> Self {
        Self::from_rows(Vec3::new(d.x, 0.0, 0.0), Vec3::new(0.0, d.y, 0.0), Vec3::new(0.0, 0.0, d.z))
    }

    pub fn column(&self, i: usize) -> Vec3 {
        let c = |r: Vec3| [r.x, r.y, r.z][i];
        Vec3::new(c(self.rows[0]), c(self.rows[1]), c(self.rows[2]))
    }

    pub fn transpose(&self) -> Self {
        Self::from_rows(self.column(0), self.column(1), self.column(2))
    }

    pub fn mul_vec(&self, v: Vec3) -> Vec3 {
        Vec3::new(self.rows[0].dot(v), self.rows[1].dot(v), self.rows[2].dot(v))
    }

    pub fn mul_mat(&self, o: &Self) -> Self {
        let t = o.transpose();
        let row = |r: Vec3| Vec3::new(r.dot(t.rows[0]), r.dot(t.rows[1]), r.dot(t.rows[2]));
        Self::from_rows(row(self.rows[0]), row(self.rows[1]), row(self.rows[2]))
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quat {
    pub w: f64,
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Default for Quat {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Quat {
    pub const IDENTITY: Self = Self { w: 1.0, x: 0.0, y: 0.0, z: 0.0 };

    pub fn from_axis_angle(axis: Vec3, angle: f64) -> Self {
        let a = axis.try_normalize().unwrap_or(Vec3::Z);
        let (s, c) = (0.5 * angle).psin_cos();
        Self { w: c, x: a.x * s, y: a.y * s, z: a.z * s }
    }

    pub fn from_rotation_vector(v: Vec3) -> Self {
        let angle = v.length();
        if angle < 1e-12 {
            return Self { w: 1.0, x: 0.5 * v.x, y: 0.5 * v.y, z: 0.5 * v.z }.normalized();
        }
        Self::from_axis_angle(v, angle)
    }

    pub fn to_rotation_vector(self) -> Vec3 {
        let q = if self.w < 0.0 { -self } else { self };
        let u = q.vector();
        let s = u.length();
        let scale = if s < 1e-8 { 2.0 / q.w } else { 2.0 * s.patan2(q.w) / s };
        u * scale
    }

    pub fn angle(self) -> f64 {
        2.0 * self.vector().length().patan2(self.w.abs())
    }

    pub fn angle_to(self, o: Self) -> f64 {
        (self.conjugate() * o).angle()
    }

    pub fn from_mat3(m: &Mat3) -> Self {
        let [r0, r1, r2] = m.rows;
        let (m00, m01, m02) = (r0.x, r0.y, r0.z);
        let (m10, m11, m12) = (r1.x, r1.y, r1.z);
        let (m20, m21, m22) = (r2.x, r2.y, r2.z);
        let trace = m00 + m11 + m22;
        let q = if trace > 0.0 {
            let s = 2.0 * (1.0 + trace).sqrt();
            Self { w: 0.25 * s, x: (m21 - m12) / s, y: (m02 - m20) / s, z: (m10 - m01) / s }
        } else if m00 > m11 && m00 > m22 {
            let s = 2.0 * (1.0 + m00 - m11 - m22).sqrt();
            Self { w: (m21 - m12) / s, x: 0.25 * s, y: (m01 + m10) / s, z: (m02 + m20) / s }
        } else if m11 > m22 {
            let s = 2.0 * (1.0 + m11 - m00 - m22).sqrt();
            Self { w: (m02 - m20) / s, x: (m01 + m10) / s, y: 0.25 * s, z: (m12 + m21) / s }
        } else {
            let s = 2.0 * (1.0 + m22 - m00 - m11).sqrt();
            Self { w: (m10 - m01) / s, x: (m02 + m20) / s, y: (m12 + m21) / s, z: 0.25 * s }
        };
        let q = q.normalized();
        if q.w < 0.0 { -q } else { q }
    }

    pub fn vector(self) -> Vec3 {
        Vec3::new(self.x, self.y, self.z)
    }

    pub fn dot(self, o: Self) -> f64 {
        self.w * o.w + self.x * o.x + self.y * o.y + self.z * o.z
    }

    pub fn length(self) -> f64 {
        self.dot(self).sqrt()
    }

    pub fn conjugate(self) -> Self {
        Self { w: self.w, x: -self.x, y: -self.y, z: -self.z }
    }

    pub fn inverse(self) -> Self {
        let n2 = self.dot(self);
        Self { w: self.w / n2, x: -self.x / n2, y: -self.y / n2, z: -self.z / n2 }
    }

    pub fn normalized(self) -> Self {
        let n = (self.w * self.w + self.x * self.x + self.y * self.y + self.z * self.z).sqrt();
        Self { w: self.w / n, x: self.x / n, y: self.y / n, z: self.z / n }
    }

    pub fn try_normalized(self) -> Option<Self> {
        (self.length() > 1e-300).then(|| self.normalized())
    }

    pub fn rotate(self, v: Vec3) -> Vec3 {
        let u = Vec3::new(self.x, self.y, self.z);
        let t = 2.0 * u.cross(v);
        v + self.w * t + u.cross(t)
    }

    pub fn inverse_rotate(self, v: Vec3) -> Vec3 {
        self.conjugate().rotate(v)
    }

    pub fn integrate(self, omega_body: Vec3, dt: f64) -> Self {
        (self * Self::from_rotation_vector(omega_body * dt)).normalized()
    }

    pub fn integrate_world(self, omega_world: Vec3, dt: f64) -> Self {
        (Self::from_rotation_vector(omega_world * dt) * self).normalized()
    }

    pub fn slerp(self, o: Self, t: f64) -> Self {
        let delta = (self.conjugate() * o).to_rotation_vector();
        self * Self::from_rotation_vector(delta * t)
    }

    pub fn to_mat3(self) -> Mat3 {
        let (w, x, y, z) = (self.w, self.x, self.y, self.z);
        Mat3::from_rows(
            Vec3::new(1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)),
            Vec3::new(2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)),
            Vec3::new(2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)),
        )
    }
}

impl Mul for Quat {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        Self {
            w: self.w * o.w - self.x * o.x - self.y * o.y - self.z * o.z,
            x: self.w * o.x + self.x * o.w + self.y * o.z - self.z * o.y,
            y: self.w * o.y - self.x * o.z + self.y * o.w + self.z * o.x,
            z: self.w * o.z + self.x * o.y - self.y * o.x + self.z * o.w,
        }
    }
}

impl Neg for Quat {
    type Output = Self;
    fn neg(self) -> Self {
        Self { w: -self.w, x: -self.x, y: -self.y, z: -self.z }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Transform {
    pub translation: Vec3,
    pub rotation: Quat,
}

impl Transform {
    pub const IDENTITY: Self = Self { translation: Vec3::ZERO, rotation: Quat::IDENTITY };

    pub const fn new(translation: Vec3, rotation: Quat) -> Self {
        Self { translation, rotation }
    }

    pub const fn from_translation(translation: Vec3) -> Self {
        Self::new(translation, Quat::IDENTITY)
    }

    pub const fn from_rotation(rotation: Quat) -> Self {
        Self::new(Vec3::ZERO, rotation)
    }

    pub fn transform_point(&self, p: Vec3) -> Vec3 {
        self.translation + self.rotation.rotate(p)
    }

    pub fn transform_vector(&self, v: Vec3) -> Vec3 {
        self.rotation.rotate(v)
    }

    pub fn inverse_transform_point(&self, p: Vec3) -> Vec3 {
        self.rotation.inverse_rotate(p - self.translation)
    }

    pub fn inverse_transform_vector(&self, v: Vec3) -> Vec3 {
        self.rotation.inverse_rotate(v)
    }

    pub fn inverse(&self) -> Self {
        let r = self.rotation.conjugate();
        Self::new(-r.rotate(self.translation), r)
    }
}

impl Mul for Transform {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        Self::new(self.transform_point(o.translation), self.rotation * o.rotation)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Vec3, b: Vec3) -> bool {
        (a - b).length() < 1e-12
    }

    #[test]
    fn quaternion_rotation_matches_matrix_and_axis_angle() {
        let q = Quat::from_axis_angle(Vec3::Z, std::f64::consts::FRAC_PI_2);
        assert!(close(q.rotate(Vec3::X), Vec3::Y));
        let q = Quat::from_axis_angle(Vec3::new(1.0, 2.0, -0.5), 0.7);
        let v = Vec3::new(0.3, -1.2, 2.0);
        assert!(close(q.rotate(v), q.to_mat3().mul_vec(v)));
        assert!(close(q.conjugate().rotate(q.rotate(v)), v));
    }

    #[test]
    fn quaternion_composition_order() {
        let a = Quat::from_axis_angle(Vec3::Z, 0.4);
        let b = Quat::from_axis_angle(Vec3::X, -1.1);
        let v = Vec3::new(1.0, 2.0, 3.0);
        assert!(close((a * b).rotate(v), a.rotate(b.rotate(v))));
    }

    #[test]
    fn rotation_vector_is_exponential_map() {
        let q = Quat::from_rotation_vector(Vec3::new(0.0, 0.0, std::f64::consts::PI));
        assert!(close(q.rotate(Vec3::X), -Vec3::X));
        let tiny = Quat::from_rotation_vector(Vec3::new(1e-14, 0.0, 0.0));
        assert!(close(tiny.rotate(Vec3::Y), Vec3::Y));
    }

    #[test]
    fn matrix_products_and_transpose() {
        let r = Quat::from_axis_angle(Vec3::new(0.2, 1.0, 0.3), 0.9).to_mat3();
        let i = r.mul_mat(&r.transpose());
        for (row, id) in i.rows.iter().zip(Mat3::IDENTITY.rows) {
            assert!(close(*row, id));
        }
    }

    #[test]
    fn cross_follows_right_hand_rule() {
        assert_eq!(Vec3::X.cross(Vec3::Y), Vec3::Z);
        assert_eq!(Vec3::Y.cross(Vec3::Z), Vec3::X);
        assert_eq!(Vec3::Z.cross(Vec3::X), Vec3::Y);
    }

    #[test]
    fn normalize() {
        let n = Vec3::new(3.0, 0.0, 4.0).try_normalize().unwrap();
        assert!((n.length() - 1.0).abs() < 1e-15);
        assert!(Vec3::ZERO.try_normalize().is_none());
    }

    use std::f64::consts::PI;

    struct Lcg(u64);
    impl Lcg {
        fn next(&mut self) -> f64 {
            self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (self.0 >> 11) as f64 / (1u64 << 52) as f64 - 1.0
        }
        fn vec(&mut self) -> Vec3 {
            Vec3::new(self.next(), self.next(), self.next())
        }
        fn quat(&mut self) -> Quat {
            Quat { w: self.next(), x: self.next(), y: self.next(), z: self.next() }.normalized()
        }
    }

    fn same_rotation(a: Quat, b: Quat, tol: f64) -> bool {
        a.dot(b).abs() > 1.0 - tol
    }

    fn mat_close(a: &Mat3, b: &Mat3, tol: f64) -> bool {
        (0..3).all(|k| (a.rows[k] - b.rows[k]).length() < tol)
    }

    #[test]
    fn quaternion_normalisation() {
        let q = Quat { w: 2.0, x: -4.0, y: 1.0, z: 2.0 };
        let n = q.normalized();
        assert!((n.length() - 1.0).abs() < 1e-15);
        assert_eq!(n, Quat { w: 0.4, x: -0.8, y: 0.2, z: 0.4 });
        assert!(Quat { w: 0.0, x: 0.0, y: 0.0, z: 0.0 }.try_normalized().is_none());
        assert_eq!(q.try_normalized(), Some(n));
        assert!(same_rotation(n.inverse(), n.conjugate(), 1e-15));
        let one = q * q.inverse();
        assert!((one.w - 1.0).abs() < 1e-15 && one.vector().length() < 1e-15);
        let v = Vec3::new(1.0, -2.0, 0.5);
        assert!((n.rotate(v).length() - v.length()).abs() < 1e-14);
    }

    #[test]
    fn quaternion_composition_is_associative_and_inverts() {
        let mut r = Lcg(1);
        for _ in 0..200 {
            let (a, b, c) = (r.quat(), r.quat(), r.quat());
            let v = r.vec();
            assert!(same_rotation((a * b) * c, a * (b * c), 1e-14));
            assert!(close((a * b * c).rotate(v), a.rotate(b.rotate(c.rotate(v)))));
            assert!(close(a.inverse_rotate(a.rotate(v)), v));
            assert!(mat_close(&(a * b).to_mat3(), &a.to_mat3().mul_mat(&b.to_mat3()), 1e-14));
        }
    }

    #[test]
    fn matrix_round_trip_every_branch() {
        let mut r = Lcg(7);
        let mut qs: Vec<Quat> = (0..500).map(|_| r.quat()).collect();
        qs.push(Quat::IDENTITY);
        for axis in [Vec3::X, Vec3::Y, Vec3::Z, Vec3::new(1.0, 1.0, 1e-9), Vec3::new(1e-9, -1.0, 1.0)] {
            qs.push(Quat::from_axis_angle(axis, PI));
            qs.push(Quat::from_axis_angle(axis, PI - 1e-9));
            qs.push(Quat::from_axis_angle(axis, 1e-9));
        }
        let mut worst = 0.0f64;
        for q in qs {
            let m = q.to_mat3();
            assert!(mat_close(&m.mul_mat(&m.transpose()), &Mat3::IDENTITY, 1e-14));
            let det = m.rows[0].dot(m.rows[1].cross(m.rows[2]));
            assert!((det - 1.0).abs() < 1e-14);
            let back = Quat::from_mat3(&m);
            assert!(back.w >= 0.0);
            assert!((back.length() - 1.0).abs() < 1e-15);
            assert!(same_rotation(back, q, 1e-15), "{q:?} -> {back:?}");
            assert!(mat_close(&back.to_mat3(), &m, 1e-14));
            worst = worst.max(back.angle_to(q));
        }
        assert!(worst < 1e-14, "worst round-trip angle {worst:e}");
        let a = Quat::from_axis_angle(Vec3::Z, 0.3);
        let b = Quat::from_axis_angle(Vec3::Z, 0.3 + 1e-12);
        assert!((a.angle_to(b) - 1e-12).abs() < 1e-15);
    }

    #[test]
    fn matrix_from_columns_is_body_axes() {
        let m = Mat3::from_rows(Vec3::new(0.0, -1.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::Z);
        let q = Quat::from_mat3(&m);
        assert!(same_rotation(q, Quat::from_axis_angle(Vec3::Z, 0.5 * PI), 1e-15));
        assert!(close(q.rotate(Vec3::X), Vec3::Y));
        let mut skew = Quat::from_axis_angle(Vec3::new(0.3, -0.2, 1.0), 1.2).to_mat3();
        skew.rows[0].x += 1e-6;
        let q = Quat::from_mat3(&skew);
        assert!((q.length() - 1.0).abs() < 1e-15);
        assert!(q.angle_to(Quat::from_axis_angle(Vec3::new(0.3, -0.2, 1.0), 1.2)) < 1e-6);
    }

    #[test]
    fn log_map_inverts_exponential_map() {
        let mut r = Lcg(3);
        for _ in 0..300 {
            let v = r.vec().try_normalize().unwrap() * (r.next().abs() * (PI - 1e-3));
            let q = Quat::from_rotation_vector(v);
            assert!(close(q.to_rotation_vector(), v), "{v:?}");
            assert!(close((-q).to_rotation_vector(), v));
            assert!((q.angle() - v.length()).abs() < 1e-14);
        }
        for tiny in [0.0, 1e-300, 1e-14, 1e-9, 1e-7] {
            let v = Vec3::new(tiny, -0.5 * tiny, 2.0 * tiny);
            let back = Quat::from_rotation_vector(v).to_rotation_vector();
            assert!((back - v).length() <= 1e-15 * v.length().max(1e-300), "{tiny:e}: {back:?}");
        }
        let q = Quat::from_rotation_vector(Vec3::new(0.0, 0.0, 1.5 * PI));
        assert!(close(q.to_rotation_vector(), Vec3::new(0.0, 0.0, -0.5 * PI)));
    }

    #[test]
    fn constant_rate_integration_is_exact() {
        let axis = Vec3::new(0.2, -0.4, 1.0).try_normalize().unwrap();
        let start = Quat::from_axis_angle(Vec3::X, 0.3);
        let (mut q, dt, n) = (start, 1e-3, 10_000);
        for _ in 0..n {
            q = q.integrate(axis, dt);
        }
        let exact = start * Quat::from_axis_angle(axis, n as f64 * dt);
        assert!(q.angle_to(exact) < 1e-12, "{:e}", q.angle_to(exact));
        assert!((q.length() - 1.0).abs() < 1e-15);
        let mut q = start;
        for _ in 0..n {
            q = q.integrate_world(axis, dt);
        }
        let exact = Quat::from_axis_angle(axis, n as f64 * dt) * start;
        assert!(q.angle_to(exact) < 1e-12);
    }

    #[test]
    fn body_rate_integration_converges_first_order() {
        let (a, b, t_end) = (1.3, 2.1, 1.0);
        let exact = |t: f64| Quat::from_axis_angle(Vec3::Z, a * t) * Quat::from_axis_angle(Vec3::X, b * t);
        let omega = |t: f64| Vec3::new(b, 0.0, 0.0) + Quat::from_axis_angle(Vec3::X, -b * t).rotate(Vec3::new(0.0, 0.0, a));
        let error = |n: usize| {
            let dt = t_end / n as f64;
            let mut q = Quat::IDENTITY;
            for k in 0..n {
                q = q.integrate(omega(k as f64 * dt), dt);
            }
            q.angle_to(exact(t_end))
        };
        let (e1, e2) = (error(1000), error(2000));
        assert!(e1 < 2e-3, "{e1:e}");
        let order = (e1 / e2).plog2();
        assert!((order - 1.0).abs() < 0.05, "order {order}");
        let error_mid = |n: usize| {
            let dt = t_end / n as f64;
            let mut q = Quat::IDENTITY;
            for k in 0..n {
                q = q.integrate(omega((k as f64 + 0.5) * dt), dt);
            }
            q.angle_to(exact(t_end))
        };
        let order = (error_mid(1000) / error_mid(2000)).plog2();
        assert!((order - 2.0).abs() < 0.1, "midpoint order {order}");
    }

    #[test]
    fn integration_stays_unit_over_a_long_run() {
        let mut q = Quat::IDENTITY;
        let mut r = Lcg(11);
        let mut worst = 0.0f64;
        for _ in 0..3_600_000 {
            q = q.integrate(r.vec() * 5.0, 1e-3);
            worst = worst.max((q.length() - 1.0).abs());
        }
        assert!(worst < 4e-16, "{worst:e}");
    }

    #[test]
    fn slerp_interpolates_at_constant_rate() {
        let a = Quat::from_axis_angle(Vec3::new(1.0, 0.5, 0.0), 0.4);
        let b = Quat::from_axis_angle(Vec3::new(-0.2, 1.0, 0.3), 2.0);
        assert!(same_rotation(a.slerp(b, 0.0), a, 1e-15));
        assert!(same_rotation(a.slerp(b, 1.0), b, 1e-15));
        let total = a.angle_to(b);
        for t in [0.1, 0.25, 0.5, 0.9] {
            let m = a.slerp(b, t);
            assert!((a.angle_to(m) - t * total).abs() < 1e-14);
            assert!((m.angle_to(b) - (1.0 - t) * total).abs() < 1e-14);
        }
        assert!(same_rotation(a.slerp(-b, 0.5), a.slerp(b, 0.5), 1e-15));
    }

    #[test]
    fn transform_maps_points_and_vectors() {
        let pose = Transform::new(Vec3::new(10.0, -3.0, 0.4), Quat::from_axis_angle(Vec3::Z, 0.5 * PI));
        assert!(close(pose.transform_point(Vec3::X), Vec3::new(10.0, -2.0, 0.4)));
        assert!(close(pose.transform_vector(Vec3::X), Vec3::Y));
        assert!(close(pose.inverse_transform_point(Vec3::new(10.0, -2.0, 0.4)), Vec3::X));
        assert!(close(pose.inverse_transform_vector(Vec3::Y), Vec3::X));
        assert_eq!(Transform::IDENTITY.transform_point(Vec3::new(1.0, 2.0, 3.0)), Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(Transform::default(), Transform::IDENTITY);
        assert_eq!(Transform::from_translation(Vec3::Z).transform_point(Vec3::X), Vec3::new(1.0, 0.0, 1.0));
        assert!(close(Transform::from_rotation(pose.rotation).transform_point(Vec3::X), Vec3::Y));
    }

    #[test]
    fn transform_composition_and_inverse() {
        let mut r = Lcg(5);
        for _ in 0..200 {
            let a = Transform::new(r.vec() * 1000.0, r.quat());
            let b = Transform::new(r.vec() * 2.0, r.quat());
            let c = Transform::new(r.vec(), r.quat());
            let p = r.vec() * 3.0;
            let tol = 1e-12 * 1000.0;
            let ab = a * b;
            assert!((ab.transform_point(p) - a.transform_point(b.transform_point(p))).length() < tol);
            assert!((((a * b) * c).transform_point(p) - (a * (b * c)).transform_point(p)).length() < tol);
            assert!((a.inverse_transform_point(a.transform_point(p)) - p).length() < tol);
            let q = r.vec() * 500.0;
            assert!((a.inverse().transform_point(q) - a.inverse_transform_point(q)).length() < tol);
            let id = a * a.inverse();
            assert!(id.translation.length() < tol);
            assert!(same_rotation(id.rotation, Quat::IDENTITY, 1e-15));
            assert!(close(a.transform_vector(p), a.rotation.rotate(p)));
        }
    }

    #[test]
    fn transform_matches_bit_for_bit_the_open_coded_form() {
        let mut r = Lcg(9);
        for _ in 0..1000 {
            let (pos, q, p) = (r.vec() * 1e3, r.quat(), r.vec() * 2.0);
            let pose = Transform::new(pos, q);
            assert_eq!(pose.transform_point(p), pos + q.rotate(p));
            assert_eq!(pose.inverse_transform_point(p), q.conjugate().rotate(p - pos));
            let w = r.vec() * 3.0;
            assert_eq!(q.integrate(w, 1e-3), (q * Quat::from_rotation_vector(w * 1e-3)).normalized());
        }
    }
}
