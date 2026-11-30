use apex_core::fmath::PortableMath;
use apex_core::math::{Mat3, Quat, Vec3};

pub fn look_rotation(forward_local: Vec3, up_local: Vec3, forward: Vec3, up: Vec3) -> Quat {
    let frame = |f: Vec3, u: Vec3| {
        let f = f.try_normalize().unwrap_or(Vec3::X);
        let u = (u - f * u.dot(f)).try_normalize().unwrap_or_else(|| any_perpendicular(f));
        let s = f.cross(u);
        Mat3::from_rows(f, u, s).transpose()
    };
    let world = frame(forward, up);
    let local = frame(forward_local, up_local);
    Quat::from_mat3(&world.mul_mat(&local.transpose())).normalized()
}

pub fn any_perpendicular(v: Vec3) -> Vec3 {
    let other = if v.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    v.cross(other).try_normalize().unwrap_or(Vec3::Z)
}

pub fn two_bone(root: Vec3, upper: f64, lower: f64, target: Vec3, pole: Vec3) -> (Vec3, Vec3) {
    let to = target - root;
    let reach = (upper + lower) * (1.0 - 1e-9);
    let d = to.length().clamp((upper - lower).abs() + 1e-9, reach);
    let u = to.try_normalize().unwrap_or(Vec3::X);
    let end = root + u * d;
    let cos_a = ((upper * upper + d * d - lower * lower) / (2.0 * upper * d)).clamp(-1.0, 1.0);
    let side = (pole - u * pole.dot(u)).try_normalize().unwrap_or_else(|| any_perpendicular(u));
    let mid = root + u * (upper * cos_a) + side * (upper * (1.0 - cos_a * cos_a).sqrt());
    (mid, end)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cylinder {
    pub point: Vec3,
    pub axis: Vec3,
    pub radius: f64,
}

impl Cylinder {
    pub fn distance_to_segment(&self, a: Vec3, b: Vec3) -> f64 {
        let axis = self.axis.try_normalize().unwrap_or(Vec3::Z);
        let off = |p: Vec3| {
            let v = p - self.point;
            v - axis * v.dot(axis)
        };
        let (pa, pb) = (off(a), off(b));
        let d = pb - pa;
        let t = if d.dot(d) > 1e-18 { (-pa.dot(d) / d.dot(d)).clamp(0.0, 1.0) } else { 0.0 };
        (pa + d * t).length()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Phalanx {
    pub axis: Vec3,
    pub radius: f64,
    pub most: f64,
}

pub fn curl(joints: &[Vec3], bones: &[Phalanx], around: &Cylinder, steps: usize) -> Vec<f64> {
    let mut points = joints.to_vec();
    let mut axes: Vec<Vec3> = bones.iter().map(|b| b.axis).collect();
    let mut angles = Vec::with_capacity(bones.len());
    for i in 0..bones.len().min(points.len().saturating_sub(1)) {
        let pivot = points[i];
        let reach = around.radius + bones[i].radius;
        let turn = |angle: f64, p: Vec3| pivot + Quat::from_axis_angle(axes[i], angle).rotate(p - pivot);
        let gap = |angle: f64| around.distance_to_segment(pivot, turn(angle, points[i + 1])) - reach;
        let most = bones[i].most;
        let angle = if gap(0.0) <= 0.0 {
            0.0
        } else {
            let n = steps.max(2);
            match (1..=n).map(|k| most * k as f64 / n as f64).find(|&a| gap(a) <= 0.0) {
                None => most,
                Some(hit) => {
                    let (mut open, mut shut) = (hit - most / n as f64, hit);
                    for _ in 0..40 {
                        let mid = 0.5 * (open + shut);
                        if gap(mid) > 0.0 {
                            open = mid;
                        } else {
                            shut = mid;
                        }
                    }
                    open
                }
            }
        };
        let q = Quat::from_axis_angle(axes[i], angle);
        for p in points.iter_mut().skip(i + 1) {
            *p = pivot + q.rotate(*p - pivot);
        }
        for a in axes.iter_mut().skip(i + 1) {
            *a = q.rotate(*a);
        }
        angles.push(angle);
    }
    angles
}

pub fn swing_twist(rotation: Quat, axis: Vec3) -> (Quat, f64) {
    let a = axis.try_normalize().unwrap_or(Vec3::Z);
    let v = Vec3::new(rotation.x, rotation.y, rotation.z);
    let p = a * v.dot(a);
    let twist = Quat { w: rotation.w, x: p.x, y: p.y, z: p.z }.try_normalized().unwrap_or(Quat::IDENTITY);
    let swing = rotation * twist.conjugate();
    let angle = 2.0 * Vec3::new(twist.x, twist.y, twist.z).dot(a).patan2(twist.w);
    (swing, angle)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn close(a: Vec3, b: Vec3) -> bool {
        (a - b).length() < 1e-9
    }

    #[test]
    fn a_look_rotation_points_one_axis_and_turns_another_toward_a_hint() {
        let q = look_rotation(Vec3::X, Vec3::Z, Vec3::Y, Vec3::new(0.0, 0.3, 1.0));
        assert!(close(q.rotate(Vec3::X), Vec3::Y));
        assert!(close(q.rotate(Vec3::Z), Vec3::Z));
        let q = look_rotation(Vec3::Z, Vec3::X, Vec3::new(1.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0));
        assert!(close(q.rotate(Vec3::Z), Vec3::new(1.0, 1.0, 0.0).try_normalize().unwrap()));
        assert!(close(q.rotate(Vec3::X), Vec3::Z));
        assert!(look_rotation(Vec3::X, Vec3::X, Vec3::Y, Vec3::Y).dot(look_rotation(Vec3::X, Vec3::X, Vec3::Y, Vec3::Y)) > 0.99);
    }

    #[test]
    fn two_bones_keep_their_lengths_and_bend_toward_the_pole() {
        let (root, target) = (Vec3::ZERO, Vec3::new(0.4, 0.1, 0.0));
        let (mid, end) = two_bone(root, 0.3, 0.25, target, Vec3::new(0.0, 0.0, -1.0));
        assert!(((mid - root).length() - 0.3).abs() < 1e-9 && ((end - mid).length() - 0.25).abs() < 1e-9);
        assert!(close(end, target) && mid.z < 0.0);
        let (_, far) = two_bone(root, 0.3, 0.25, Vec3::new(5.0, 0.0, 0.0), Vec3::Z);
        assert!((far.length() - 0.55).abs() < 1e-6, "out of reach: the arm straightens toward it");
    }

    #[test]
    fn a_finger_curls_until_each_bone_touches_the_grip() {
        let grip = Cylinder { point: Vec3::new(0.0, 0.0, 0.0), axis: Vec3::Z, radius: 0.0125 };
        let joints = [Vec3::new(-0.03, -0.03, 0.0), Vec3::new(0.014, -0.03, 0.0), Vec3::new(0.041, -0.03, 0.0), Vec3::new(0.062, -0.03, 0.0)];
        let bone = |radius: f64| Phalanx { axis: Vec3::Z, radius, most: 100f64.to_radians() };
        let bones = [bone(0.009), bone(0.008), bone(0.007)];
        let angles = curl(&joints, &bones, &grip, 64);
        assert_eq!(angles.len(), 3);
        assert!(angles.iter().all(|a| (0.0..=100f64.to_radians() + 1e-12).contains(a)), "{angles:?}");
        let mut p = joints.to_vec();
        for (i, a) in angles.iter().enumerate() {
            let q = Quat::from_axis_angle(Vec3::Z, *a);
            let pivot = p[i];
            for x in p.iter_mut().skip(i + 1) {
                *x = pivot + q.rotate(*x - pivot);
            }
        }
        for i in 0..3 {
            let gap = grip.distance_to_segment(p[i], p[i + 1]) - grip.radius - bones[i].radius;
            assert!(gap > -1e-6 && gap < 3e-4, "bone {i} is {gap} off the grip, angles {angles:?}");
        }
        let wrap = (p[3].y).patan2(p[3].x).to_degrees();
        assert!(wrap > 60.0 && wrap < 180.0, "the tip comes round the grip: {wrap} deg");
    }

    #[test]
    fn a_rotation_splits_into_its_twist_about_an_axis_and_the_swing() {
        let twist = Quat::from_axis_angle(Vec3::X, 0.7);
        let swing = Quat::from_axis_angle(Vec3::Y, 0.4);
        let (s, a) = swing_twist(swing * twist, Vec3::X);
        assert!((a - 0.7).abs() < 1e-9 && s.dot(swing).abs() > 1.0 - 1e-12);
        assert!((swing_twist(Quat::from_axis_angle(Vec3::X, PI - 0.1), Vec3::X).1 - (PI - 0.1)).abs() < 1e-9);
        assert!(swing_twist(Quat::from_axis_angle(Vec3::Z, FRAC_PI_2), Vec3::X).1.abs() < 1e-12);
    }
}
