use apex_core::fmath::PortableMath;
use crate::body::Hold;
use crate::cockpit::{GRIP_RADIUS, RIM_RADIUS, WHEEL_CENTRE, wheel_pose};
use apex_core::math::{Mat3, Quat, Vec3};
use apex_render::Mesh;
use apex_render::mesh::{LoftSection, lathe, loft, superellipse, z_to};
use std::f64::consts::{FRAC_PI_2, PI};

pub const SHOULDER: Vec3 = Vec3::new(-0.44, 0.175, 0.635);
pub const UPPER_ARM: f64 = 0.30;
pub const FOREARM: f64 = 0.33;
const MAX_REACH: f64 = 0.99;
const ELBOW_DOWN: f64 = 0.6;
const COCKPIT_INNER: f64 = 0.235;
const COCKPIT_TOP: f64 = 0.56;

pub const REGRIP_STEP: f64 = 100.0 * PI / 180.0;
pub const REACH_UP: f64 = 60.0 * PI / 180.0;
pub const REGRIP_BLEND: f64 = 0.12;

const SHOULDER_R: f64 = 0.048;
const ELBOW_R: f64 = 0.042;
#[cfg(test)]
const FIST: Vec3 = Vec3::new(0.050, 0.032, 0.054);
const FOREARM_R: f64 = 0.044;

pub const SLEEVE_COLOR: [f32; 3] = [0.10, 0.10, 0.12];
pub const GLOVE_COLOR: [f32; 3] = [0.17, 0.028, 0.024];
const GRIP_COLOR: [f32; 3] = [0.10, 0.02, 0.018];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArmPose {
    pub shoulder: Vec3,
    pub elbow: Vec3,
    pub grip: Vec3,
    pub forearm: Quat,
}

impl ArmPose {
    pub fn upper_arm(&self) -> Quat {
        z_to((self.elbow - self.shoulder) * (1.0 / UPPER_ARM))
    }
}

fn hand(side: f64, steering_wheel_angle: f64) -> (f64, f64) {
    let a = side * steering_wheel_angle;
    let x = (a + REACH_UP) / REGRIP_STEP;
    let n = x.round();
    let d = (x - n) * REGRIP_STEP;
    let h = 0.5 * REGRIP_BLEND;
    let (k, moving) = if d.abs() < h {
        let t = (d + h) / REGRIP_BLEND;
        (n - 1.0 + t * t * (3.0 - 2.0 * t), (PI * t).psin())
    } else {
        (x.floor(), 0.0)
    };
    (side * (FRAC_PI_2 + a - REGRIP_STEP * k), moving)
}

#[cfg(test)]
pub fn regrips(side: f64, lock: f64) -> Vec<f64> {
    let n = (lock / REGRIP_STEP).ceil() as i32 + 1;
    (-n..=n).map(|k| side * (f64::from(k) * REGRIP_STEP - REACH_UP)).filter(|a| a.abs() <= lock).collect()
}

fn on_rim(side: f64, steering_wheel_angle: f64, hold: Hold) -> f64 {
    match hold {
        Hold::Shuffle => hand(side, steering_wheel_angle).0,
        Hold::Grips { from, to } => side * 0.5 * (from + to) + steering_wheel_angle,
    }
}

fn grip(side: f64, rim_angle: f64, wheel_shift: Vec3) -> (Vec3, Vec3) {
    let mount = wheel_pose(0.0).rotation;
    let (s, c) = rim_angle.psin_cos();
    let at = WHEEL_CENTRE + wheel_shift + mount.rotate(Vec3::new(0.0, RIM_RADIUS * s, RIM_RADIUS * c));
    let along = mount.rotate(Vec3::new(0.0, -c, s) * side);
    (at, along)
}

pub fn pose(steering_wheel_angle: f64, hold: Hold, wheel_shift: Vec3) -> [ArmPose; 2] {
    [1.0, -1.0].map(|side| arm(side, on_rim(side, steering_wheel_angle, hold), wheel_shift))
}

fn arm(side: f64, rim_angle: f64, wheel_shift: Vec3) -> ArmPose {
    let (grip, along) = grip(side, rim_angle, wheel_shift);
    let mut shoulder = Vec3::new(SHOULDER.x, side * SHOULDER.y, SHOULDER.z);
    let reach = MAX_REACH * (UPPER_ARM + FOREARM);
    let to_grip = grip - shoulder;
    let d = to_grip.length();
    if d > reach {
        shoulder = grip - to_grip * (reach / d);
    }
    let d = (grip - shoulder).length();
    let u = (grip - shoulder) * (1.0 / d);
    let cos_a = ((UPPER_ARM * UPPER_ARM + d * d - FOREARM * FOREARM) / (2.0 * UPPER_ARM * d)).clamp(-1.0, 1.0);
    let elbow_at = |down: f64| {
        let pole = Vec3::new(0.0, side * down.pcos(), -down.psin());
        let v = (pole - u * pole.dot(u)).try_normalize().unwrap_or(Vec3::new(0.0, side, 0.0));
        shoulder + u * (UPPER_ARM * cos_a) + v * (UPPER_ARM * (1.0 - cos_a * cos_a).sqrt())
    };
    let mut elbow = elbow_at(ELBOW_DOWN);
    if !inside_cockpit(shoulder, elbow, grip) {
        let (mut fits, mut fails) = (-FRAC_PI_2, ELBOW_DOWN);
        for _ in 0..24 {
            let mid = 0.5 * (fits + fails);
            if inside_cockpit(shoulder, elbow_at(mid), grip) {
                fits = mid;
            } else {
                fails = mid;
            }
        }
        elbow = elbow_at(fits);
    }
    let z = (grip - elbow) * (1.0 / FOREARM);
    let x = (along - z * along.dot(z)).try_normalize().unwrap_or_else(|| z.cross(Vec3::Y).try_normalize().unwrap_or(Vec3::X));
    let y = z.cross(x);
    let forearm = Quat::from_mat3(&Mat3::from_rows(x, y, z).transpose());
    ArmPose { shoulder, elbow, grip, forearm }
}

fn inside_cockpit(shoulder: Vec3, elbow: Vec3, grip: Vec3) -> bool {
    let fits = |p: Vec3, r: f64| p.z - r >= COCKPIT_TOP || p.y.abs() + r <= COCKPIT_INNER;
    (0..=8).all(|k| {
        let t = f64::from(k) / 8.0;
        fits(shoulder + (elbow - shoulder) * t, SHOULDER_R + (ELBOW_R - SHOULDER_R) * t) && fits(elbow + (grip - elbow) * t, FOREARM_R)
    })
}

#[derive(Debug, Clone, Copy)]
pub struct Detail {
    pub around: usize,
    pub cap: usize,
    pub along: usize,
}

pub const FULL: Detail = Detail { around: 28, cap: 6, along: 12 };

fn limb(keys: &[(f64, f64)], detail: Detail) -> Mesh {
    let radius = |z: f64| {
        let k = keys.windows(2).find(|w| z <= w[1].0).unwrap_or(&keys[keys.len() - 2..]);
        let t = ((z - k[0].0) / (k[1].0 - k[0].0)).clamp(0.0, 1.0);
        k[0].1 + (k[1].1 - k[0].1) * t * t * (3.0 - 2.0 * t)
    };
    let ((z0, r0), (z1, r1)) = (keys[0], keys[keys.len() - 1]);
    let n = detail.cap.max(1);
    let mut profile = Vec::new();
    for k in 0..=n {
        let a = -FRAC_PI_2 + FRAC_PI_2 * k as f64 / n as f64;
        profile.push([r0 * a.pcos(), z0 + r0 * a.psin()]);
    }
    let m = detail.along.max(1) + 1;
    for k in 1..m {
        let z = z0 + (z1 - z0) * k as f64 / m as f64;
        profile.push([radius(z), z]);
    }
    for k in 0..=n {
        let a = FRAC_PI_2 * k as f64 / n as f64;
        profile.push([r1 * a.pcos(), z1 + r1 * a.psin()]);
    }
    profile[0][0] = 0.0;
    let last = profile.len() - 1;
    profile[last][0] = 0.0;
    lathe(&profile, detail.around, false)
}

pub fn upper_arm(detail: Detail) -> Mesh {
    limb(&[(0.0, SHOULDER_R), (0.05, 0.051), (0.12, 0.049), (0.20, 0.045), (0.26, 0.042), (UPPER_ARM, 0.040)], detail)
}

const CUFF: (f64, f64) = (0.185, 0.262);
const KNIT_CUFF: (f64, f64) = (0.168, 0.19);
pub const CUFF_COLOR: [f32; 3] = [0.035, 0.035, 0.04];

fn rim_frame() -> Quat {
    Quat::from_mat3(&Mat3::from_rows(Vec3::Y, Vec3::Z, Vec3::X).transpose())
}

fn finger(x: f64, half_width: f64, end: f64) -> Mesh {
    let thick = 0.0085;
    let r = GRIP_RADIUS + thick - 0.0008;
    let n = 8;
    let outline = |scale: f64| superellipse(thick * scale, half_width * scale.sqrt(), 2.6, 8);
    let start = -0.6;
    let at = |b: f64| Vec3::new(-r * b.pcos(), r * b.psin(), x);
    let mut sections: Vec<LoftSection> = (0..=n).map(|k| LoftSection { center: at(start + (end - start) * k as f64 / n as f64), outline: outline(1.0) }).collect();
    let (s, c) = end.psin_cos();
    let ahead = Vec3::new(s, c, 0.0);
    for (dt, scale) in [(0.003, 0.8), (0.005, 0.45)] {
        sections.push(LoftSection { center: at(end) + ahead * dt, outline: outline(scale) });
    }
    loft(&sections, true)
}

pub fn forearm(detail: Detail) -> Mesh {
    let mut m = limb(&[(0.0, 0.040), (0.06, ELBOW_R), (0.14, 0.036), (0.205, 0.030)], detail).with_color(SLEEVE_COLOR);
    let (c0, c1) = CUFF;
    let cuff = lathe(
        &[[0.0, c0], [0.036, c0], [0.0395, c0 + 0.004], [0.0385, c0 + 0.010], [0.033, c0 + 0.035], [0.0285, c1 - 0.008], [0.0275, c1], [0.0, c1]],
        detail.around,
        false,
    );
    m.append(&cuff.with_color(GLOVE_COLOR));
    let (k0, k1) = KNIT_CUFF;
    let knit = lathe(&[[0.0, k0], [0.0305, k0], [0.0325, k0 + 0.003], [0.0325, k1 - 0.003], [0.0305, k1], [0.0, k1]], detail.around, false);
    m.append(&knit.with_color(CUFF_COLOR));
    let back = lathe(&[[0.0, 0.0], [0.6, 0.003], [0.88, 0.012], [1.0, 0.030], [0.96, 0.052], [0.78, 0.066], [0.0, 0.074]], detail.around, false)
        .scaled(Vec3::new(0.038, 0.018, 1.0))
        .transformed(Quat::IDENTITY, Vec3::new(0.0, -0.012, c1 - 0.012));
    m.append(&back.with_color(GLOVE_COLOR));
    let fingers = [(0.0255, 0.0082, 3.95), (0.0085, 0.0086, 4.1), (-0.0085, 0.0084, 4.0), (-0.0250, 0.0074, 3.75)];
    let to_forearm = |mesh: Mesh| mesh.transformed(rim_frame(), Vec3::new(0.0, 0.0, FOREARM));
    for (x, w, end) in fingers {
        m.append(&to_forearm(finger(x, w, end)).with_color(GRIP_COLOR));
    }
    let (a, b) = (Vec3::new(0.010, 0.002, FOREARM - 0.026), Vec3::new(0.040, 0.006, FOREARM - 0.022));
    let thumb = limb(&[(0.0, 0.0095), (0.02, 0.0088), ((b - a).length(), 0.0078)], Detail { along: 2, ..detail });
    m.append(&thumb.transformed(z_to((b - a).try_normalize().unwrap_or(Vec3::X)), a).with_color(GLOVE_COLOR));
    m
}

fn mirrored_y(mut mesh: Mesh) -> Mesh {
    for v in &mut mesh.vertices {
        v.position[1] = -v.position[1];
        v.normal[1] = -v.normal[1];
    }
    for t in mesh.indices.as_chunks_mut::<3>().0 {
        t.swap(1, 2);
    }
    mesh
}

pub fn forearm_right(detail: Detail) -> Mesh {
    mirrored_y(forearm(detail))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn merged(steering_wheel_angle: f64, detail: Detail) -> Mesh {
        merged_on(steering_wheel_angle, Hold::Shuffle, Vec3::ZERO, detail)
    }

    fn merged_on(steering_wheel_angle: f64, hold: Hold, wheel_shift: Vec3, detail: Detail) -> Mesh {
        let mut m = Mesh::new();
        for (a, side) in pose(steering_wheel_angle, hold, wheel_shift).into_iter().zip([1.0, -1.0]) {
            m.append(&upper_arm(detail).transformed(a.upper_arm(), a.shoulder));
            let forearm = if side > 0.0 { forearm(detail) } else { forearm_right(detail) };
            m.append(&forearm.transformed(a.forearm, a.elbow));
        }
        m
    }

    fn angles() -> impl Iterator<Item = f64> {
        (-700..=700).map(|k| f64::from(k) * 0.005)
    }

    const LOCK: f64 = 3.5;

    #[test]
    fn meshes_are_closed_with_unit_outward_normals() {
        for (name, m) in [
            ("upper arm", upper_arm(FULL)),
            ("forearm", forearm(FULL)),
            ("right forearm", forearm_right(FULL)),
            ("merged", merged(0.7, FULL)),
        ] {
            assert!(m.triangle_count() > 0, "{name}: empty");
            assert!(m.signed_volume() > 0.0, "{name} inside out");
            assert!(m.min_normal_agreement() > 0.0, "{name}: a normal points inwards");
            assert!(m.max_normal_length_error() < 1e-5, "{name}: normals not unit");
            assert_eq!(m.degenerate_triangles(), 0, "{name}: degenerate triangles");
            assert_eq!(m.open_edges(), 0, "{name}: not closed");
        }

        let (lo, hi) = forearm(FULL).bounds();
        assert!(hi.x <= FIST.x + 1e-6 && lo.x >= -FIST.x - 1e-6, "hand {lo:?} .. {hi:?}");
        assert!(hi.z <= FOREARM + FIST.y + 1e-6, "hand {hi:?}");
        const { assert!(FIST.x > GRIP_RADIUS && FIST.y > GRIP_RADIUS) };
    }

    #[test]
    fn hands_stay_on_the_rim_with_arms_of_constant_length() {
        for a in angles() {
            let pose = wheel_pose(a);
            for (arm, side) in pose_of(a) {
                assert!(((arm.elbow - arm.shoulder).length() - UPPER_ARM).abs() < 1e-9, "upper arm at {a}");
                assert!(((arm.grip - arm.elbow).length() - FOREARM).abs() < 1e-9, "forearm at {a}");
                let local = pose.inverse_transform_point(arm.grip);
                assert!(local.x.abs() < 1e-9 && (local.y.phypot(local.z) - RIM_RADIUS).abs() < 1e-9, "grip off the rim at {local:?} at {a}");
                let home = Vec3::new(SHOULDER.x, side * SHOULDER.y, SHOULDER.z);
                let moved = arm.shoulder - home;
                assert!(moved.length() < 0.06 && moved.x >= -1e-12, "shoulder moved {moved:?} at {a}");
                let mid = (arm.shoulder + arm.grip) * 0.5;
                assert!((arm.elbow.y - mid.y) * side > 0.0, "elbow at {:?} for {a}", arm.elbow);
                assert!(arm.elbow.z < arm.shoulder.z + 0.05, "elbow at {:?} for {a}", arm.elbow);
                let z = arm.forearm.rotate(Vec3::Z);
                assert!((arm.elbow + z * FOREARM - arm.grip).length() < 1e-9);
                let radial = Vec3::new(0.0, local.y, local.z) * (1.0 / RIM_RADIUS);
                let tangent = pose.rotation.rotate(Vec3::new(0.0, -radial.z, radial.y)) * side;
                assert!(arm.forearm.rotate(Vec3::X).dot(tangent) > 0.0, "fist across the rim at {a}");
                let inward = pose.rotation.rotate(-radial) * side;
                assert!(arm.forearm.rotate(Vec3::Y).dot(inward) > 0.0, "palm the wrong side at {a}");
                assert!((arm.upper_arm().rotate(Vec3::Z) * UPPER_ARM + arm.shoulder - arm.elbow).length() < 1e-9);
            }
        }
        let [l, r] = pose(0.0, Hold::Shuffle, Vec3::ZERO);
        assert!((l.grip - (WHEEL_CENTRE + Vec3::new(0.0, RIM_RADIUS, 0.0))).length() < 1e-12);
        assert!((r.grip - (WHEEL_CENTRE - Vec3::new(0.0, RIM_RADIUS, 0.0))).length() < 1e-12);
        assert!((l.shoulder - SHOULDER).length() < 1e-12);
        assert!(l.forearm.rotate(Vec3::X).z > 0.9 && r.forearm.rotate(Vec3::X).z > 0.9, "fists up the rim");
        let [l, r] = pose(0.6, Hold::Shuffle, Vec3::ZERO);
        assert!(l.grip.z < WHEEL_CENTRE.z - 0.05 && r.grip.z > WHEEL_CENTRE.z + 0.05);
    }

    fn pose_of(a: f64) -> [(ArmPose, f64); 2] {
        let [l, r] = pose(a, Hold::Shuffle, Vec3::ZERO);
        [(l, 1.0), (r, -1.0)]
    }

    #[test]
    fn hands_take_hold_again_one_at_a_time() {
        let h = 0.5 * REGRIP_BLEND;
        let near = |side: f64, a: f64| regrips(side, LOCK + 1.0).iter().any(|r| (a - r).abs() < h);
        let left = regrips(1.0, LOCK);
        let right = regrips(-1.0, LOCK);
        assert!(left.iter().any(|a| (a - 40f64.to_radians()).abs() < 1e-9) && left.iter().any(|a| (a + 60f64.to_radians()).abs() < 1e-9), "{left:?}");
        assert!(left.iter().all(|a| right.iter().all(|b| (a - b).abs() > REGRIP_BLEND + 0.1)), "{left:?} {right:?}");
        assert_eq!(left.len(), 4, "two regrips each way within the lock: {left:?}");
        let step = 0.0005;
        for k in -7000..=7000 {
            let a = f64::from(k) * step;
            let (l, r) = (hand(1.0, a), hand(-1.0, a));
            assert!(l.1 == 0.0 || r.1 == 0.0, "both hands sliding at {a}");
            for (side, (angle, moving)) in [(1.0, l), (-1.0, r)] {
                assert_eq!(moving > 0.0, near(side, a), "side {side} at {a}: moving {moving}");
                let from_top = side * angle;
                assert!(from_top > 20f64.to_radians() && from_top < 160f64.to_radians(), "side {side} at {a}: {:.1} deg", angle.to_degrees());
                let next = hand(side, a + step);
                let d = next.0 - angle;
                if moving == 0.0 && next.1 == 0.0 {
                    assert!((d - step).abs() < 1e-9, "side {side} slipped at {a}: {d}");
                } else {
                    assert!(d.abs() < 2.0 * REGRIP_STEP * step / REGRIP_BLEND, "side {side} jumped at {a}: {d}");
                }
            }
            let m = hand(1.0, -a);
            assert!((r.0 + m.0).abs() < 1e-12 && r.1 == m.1);
        }
        for a in [0.0, 0.3, -0.5] {
            assert!((hand(1.0, a).0 - hand(1.0, a + REGRIP_STEP).0).abs() < 1e-9);
        }
    }

    fn segment_distance(p: Vec3, q: Vec3, r: Vec3, s: Vec3) -> f64 {
        let n = 200;
        (0..=n)
            .map(|i| {
                let a = p + (q - p) * (f64::from(i) / f64::from(n));
                let d = s - r;
                let t = ((a - r).dot(d) / d.dot(d)).clamp(0.0, 1.0);
                (a - (r + d * t)).length()
            })
            .fold(f64::MAX, f64::min)
    }

    #[test]
    fn arms_keep_clear_of_the_drivers_view() {
        let eye = crate::cockpit::EYE;
        let fist = FIST.x.max(FIST.y).max(FIST.z);
        for a in angles().step_by(5) {
            for (arm, _) in pose_of(a) {
                let targets = if a.abs() <= 1.05 { crate::cockpit::sight_targets() } else { vec![crate::cockpit::sight_targets()[0]] };
                for t in targets {
                    let upper = segment_distance(eye, t, arm.shoulder, arm.elbow);
                    let fore = segment_distance(eye, t, arm.elbow, arm.grip);
                    let hand = segment_distance(eye, t, arm.grip, arm.grip);
                    assert!(upper > SHOULDER_R && fore > ELBOW_R && hand > fist, "at {a:.2} rad an arm hides {t:?}: {upper:.3} {fore:.3} {hand:.3}");
                }
            }
        }
    }

    #[test]
    fn arms_fit_the_cockpit() {
        let (hc, hr) = crate::car_model::HELMET;
        for a in angles().step_by(10) {
            let m = merged(a, FULL);
            for v in &m.vertices {
                let p = Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2]));
                if p.z < COCKPIT_TOP {
                    assert!(p.y.abs() < COCKPIT_INNER + 1e-3, "arm through the cockpit wall at {p:?} ({a})");
                }
                assert!((p - hc).length() > hr, "arm in the helmet at {p:?} ({a})");
            }
        }
    }

    fn three_quarters_of_a_turn_each_way() -> impl Iterator<Item = f64> {
        (-950..=950).map(|k| f64::from(k) * 0.005)
    }

    fn f4() -> crate::body::Body {
        crate::body::Body::parse(include_str!("../../../data/visual/bodies/f4.toml")).unwrap()
    }

    #[test]
    fn hands_hold_the_grips_of_a_wheel_with_grips_at_every_angle() {
        let body = f4();
        let (hold, shift) = (body.cockpit.hold(), body.cockpit.wheel_shift());
        let (from, to) = hold.grips().unwrap();
        let middle = 0.5 * (from + to);
        for a in three_quarters_of_a_turn_each_way() {
            let pose = wheel_pose(a);
            for (arm, side) in super::pose(a, hold, shift).into_iter().zip([1.0, -1.0]) {
                assert!(((arm.elbow - arm.shoulder).length() - UPPER_ARM).abs() < 1e-9, "upper arm at {a}");
                assert!(((arm.grip - arm.elbow).length() - FOREARM).abs() < 1e-9, "forearm at {a}");
                let local = pose.inverse_transform_point(arm.grip - shift);
                assert!(local.x.abs() < 1e-9 && (local.y.phypot(local.z) - RIM_RADIUS).abs() < 1e-9, "grip off the rim at {local:?} at {a}");
                let off_top = (side * local.y).patan2(local.z);
                assert!((off_top - middle).abs() < 1e-9 && off_top > from && off_top < to, "side {side} at {a}: {:.1} deg off the top", off_top.to_degrees());
                let radial = Vec3::new(0.0, local.y, local.z) * (1.0 / RIM_RADIUS);
                let tangent = pose.rotation.rotate(Vec3::new(0.0, -radial.z, radial.y)) * side;
                assert!(arm.forearm.rotate(Vec3::X).dot(tangent) > 0.0, "fist across the grip at {a}");
                let moved = arm.shoulder - Vec3::new(SHOULDER.x, side * SHOULDER.y, SHOULDER.z);
                assert!(moved.length() < 0.06 && moved.x >= -1e-12, "shoulder moved {moved:?} at {a}");
            }
        }
    }

    #[test]
    fn arms_on_the_grips_fit_the_cockpit() {
        let body = f4();
        let (hc, hr) = crate::car_model::HELMET;
        for a in three_quarters_of_a_turn_each_way().step_by(10) {
            let m = merged_on(a, body.cockpit.hold(), body.cockpit.wheel_shift(), FULL);
            for v in &m.vertices {
                let p = Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2]));
                if p.z < COCKPIT_TOP {
                    assert!(p.y.abs() < COCKPIT_INNER + 1e-3, "arm through the cockpit wall at {p:?} ({a})");
                }
                assert!((p - hc).length() > hr, "arm in the helmet at {p:?} ({a})");
            }
        }
    }
}
