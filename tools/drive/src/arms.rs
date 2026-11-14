//! The driver's arms and gloves: from the shoulders (on the torso,
//! `car_model::DRIVER`) to the steering wheel's rim, hands at a quarter to
//! three, following the wheel as it turns.
//!
//! Each arm is two bones of fixed length (shoulder to elbow, elbow to the
//! middle of the grip) solved by two-bone inverse kinematics, the elbow
//! bending out and down. The hands stay on the rim at every angle: past
//! about a half turn the arms cross over, as they would if the driver kept
//! hold (an approximation of shuffling the hands round). Where the grip is
//! out of reach the shoulder comes forward to it, as a driver's does, by at
//! most a few centimetres.
//!
//! Built in the car's ground frame (body axes, origin on the ground under
//! the CG at ride height) like the rest of the car. Each arm is two meshes,
//! the upper arm and the forearm with its glove, so four draws per car in
//! full detail; the coarser levels merge them, straight ahead, into the
//! body (`car_model::lod_parts`). Rendering only.

use crate::cockpit::{RIM_RADIUS, wheel_pose};
use apex_core::math::{Mat3, Quat, Vec3};
use apex_render::Mesh;
use apex_render::mesh::{lathe, sphere, z_to};
use std::f64::consts::FRAC_PI_2;

/// The left shoulder joint's centre (ground frame); the right one mirrors
/// it in y. Inside the torso's top corner, below the helmet.
pub const SHOULDER: Vec3 = Vec3::new(-0.44, 0.175, 0.635);
/// Shoulder to elbow, and elbow to the middle of the grip (forearm and
/// hand) [m]: a driver of average size.
pub const UPPER_ARM: f64 = 0.30;
pub const FOREARM: f64 = 0.33;
/// The arm is never quite straight: the grip is at most this share of the
/// two bones' length from the shoulder.
const MAX_REACH: f64 = 0.99;
/// Which way the left elbow points: out and down, this far below the
/// horizontal [rad] (the right mirrors it). Where that would put the arm
/// through the cockpit's side, the elbow rises until it clears it.
const ELBOW_DOWN: f64 = 0.6;
/// The cockpit's sides (`car_model::COCKPIT_SIDE`): their inner faces' y
/// and the lowest of their tops [m]. The arms stay inside below the tops.
const COCKPIT_INNER: f64 = 0.235;
const COCKPIT_TOP: f64 = 0.56;

/// The sleeve's radius at the shoulder and elbow, and at the wrist [m].
const SHOULDER_R: f64 = 0.048;
const ELBOW_R: f64 = 0.040;
const WRIST_R: f64 = 0.032;
/// The sleeve ends and the glove's cuff starts this far from the elbow [m].
const SLEEVE: f64 = 0.20;
/// The glove's cuff: from the sleeve to the wrist [m].
const CUFF_END: f64 = 0.27;
/// The gloved fist round the rim: its half sizes along the rim (across the
/// knuckles), across it and along the forearm, and how far short of the
/// grip's middle its centre sits [m].
const FIST: Vec3 = Vec3::new(0.044, 0.036, 0.054);
const FIST_BACK: f64 = 0.01;

/// The suit's sleeves and the gloves (vertex colours of the forearm mesh).
pub const SLEEVE_COLOR: [f32; 3] = [0.10, 0.10, 0.12];
pub const GLOVE_COLOR: [f32; 3] = [0.17, 0.028, 0.024];

/// One arm posed: the shoulder (where it is reaching from), the elbow,
/// the grip (on the rim's centreline) and the forearm's orientation
/// (+z along it to the grip, +x along the rim through the fist).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArmPose {
    pub shoulder: Vec3,
    pub elbow: Vec3,
    pub grip: Vec3,
    pub forearm: Quat,
}

impl ArmPose {
    /// The upper arm's orientation: +z from the shoulder to the elbow.
    pub fn upper_arm(&self) -> Quat {
        z_to((self.elbow - self.shoulder) * (1.0 / UPPER_ARM))
    }
}

/// Where the hand on `side` (+1 left, -1 right) holds the rim with the
/// wheel at `steering_wheel_angle`: at a quarter to three when straight
/// (ground frame), and the rim's direction there.
fn grip(side: f64, steering_wheel_angle: f64) -> (Vec3, Vec3) {
    let pose = wheel_pose(steering_wheel_angle);
    // Wheel frame: y left, z up the rim's plane.
    let at = pose.transform_point(Vec3::new(0.0, side * RIM_RADIUS, 0.0));
    let along = pose.rotation.rotate(Vec3::Z);
    (at, along)
}

/// Both arms, left then right, with the wheel at `steering_wheel_angle`
/// [rad] (ISO: positive turned left).
pub fn pose(steering_wheel_angle: f64) -> [ArmPose; 2] {
    [1.0, -1.0].map(|side| arm(side, steering_wheel_angle))
}

fn arm(side: f64, steering_wheel_angle: f64) -> ArmPose {
    let (grip, along) = grip(side, steering_wheel_angle);
    let mut shoulder = Vec3::new(SHOULDER.x, side * SHOULDER.y, SHOULDER.z);
    let reach = MAX_REACH * (UPPER_ARM + FOREARM);
    let to_grip = grip - shoulder;
    let d = to_grip.length();
    if d > reach {
        // Out of reach: the shoulder comes forward to it.
        shoulder = grip - to_grip * (reach / d);
    }
    let d = (grip - shoulder).length();
    let u = (grip - shoulder) * (1.0 / d);
    // The elbow, in the plane of the shoulder, grip and pole (law of
    // cosines for the angle at the shoulder).
    let cos_a = ((UPPER_ARM * UPPER_ARM + d * d - FOREARM * FOREARM) / (2.0 * UPPER_ARM * d)).clamp(-1.0, 1.0);
    let elbow_at = |down: f64| {
        let pole = Vec3::new(0.0, side * down.cos(), -down.sin());
        let v = (pole - u * pole.dot(u)).try_normalize().unwrap_or(Vec3::new(0.0, side, 0.0));
        shoulder + u * (UPPER_ARM * cos_a) + v * (UPPER_ARM * (1.0 - cos_a * cos_a).sqrt())
    };
    // The lowest elbow that keeps the arm inside the cockpit (bisected: it
    // moves smoothly as the wheel turns).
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
    // The forearm's frame: z along it, x along the rim (square to z).
    let z = (grip - elbow) * (1.0 / FOREARM);
    let x = (along - z * along.dot(z)).try_normalize().unwrap_or_else(|| z.cross(Vec3::Y).try_normalize().unwrap_or(Vec3::X));
    let y = z.cross(x);
    let forearm = Quat::from_mat3(&Mat3::from_rows(x, y, z).transpose());
    ArmPose { shoulder, elbow, grip, forearm }
}

/// Whether an arm with these joints keeps inside the cockpit's sides
/// (where it is below their tops), sleeves and all.
fn inside_cockpit(shoulder: Vec3, elbow: Vec3, grip: Vec3) -> bool {
    let fits = |p: Vec3, r: f64| p.z - r >= COCKPIT_TOP || p.y.abs() + r <= COCKPIT_INNER;
    (0..=8).all(|k| {
        let t = f64::from(k) / 8.0;
        fits(shoulder + (elbow - shoulder) * t, SHOULDER_R + (ELBOW_R - SHOULDER_R) * t) && fits(elbow + (grip - elbow) * t, ELBOW_R.max(FIST.x))
    })
}

/// How finely the arms are built: segments round them.
#[derive(Debug, Clone, Copy)]
pub struct Detail {
    pub around: usize,
    /// Rings in each rounded end.
    pub cap: usize,
}

pub const FULL: Detail = Detail { around: 16, cap: 4 };
pub const MID: Detail = Detail { around: 8, cap: 2 };

/// A tapered capsule along +z from 0 to `length`, radius `r0` round its
/// start and `r1` round its end.
fn capsule(length: f64, r0: f64, r1: f64, detail: Detail) -> Mesh {
    let n = detail.cap.max(1);
    let mut profile = Vec::with_capacity(2 * n + 2);
    for k in 0..=n {
        let a = -FRAC_PI_2 + FRAC_PI_2 * k as f64 / n as f64;
        profile.push([r0 * a.cos(), r0 * a.sin()]);
    }
    for k in 0..=n {
        let a = FRAC_PI_2 * k as f64 / n as f64;
        profile.push([r1 * a.cos(), length + r1 * a.sin()]);
    }
    // The poles exactly on the axis.
    profile[0][0] = 0.0;
    let last = profile.len() - 1;
    profile[last][0] = 0.0;
    lathe(&profile, detail.around, false)
}

/// The upper arm: shoulder at the origin, elbow at +z [`UPPER_ARM`].
pub fn upper_arm(detail: Detail) -> Mesh {
    capsule(UPPER_ARM, SHOULDER_R, ELBOW_R, detail)
}

/// The forearm and glove: elbow at the origin, the grip's middle at +z
/// [`FOREARM`], the fist wide along x (the rim runs through it). The
/// sleeve and glove carry their colours as vertex colours.
pub fn forearm(detail: Detail) -> Mesh {
    let mut m = capsule(SLEEVE, ELBOW_R, WRIST_R + 0.002, detail).with_color(SLEEVE_COLOR);
    let cuff = lathe(&[[0.0, SLEEVE - 0.01], [WRIST_R + 0.005, SLEEVE - 0.01], [WRIST_R, CUFF_END], [0.0, CUFF_END]], detail.around, false);
    m.append(&cuff.with_color(GLOVE_COLOR));
    let fist = sphere(1.0, detail.around).scaled(FIST).transformed(Quat::IDENTITY, Vec3::new(0.0, 0.0, FOREARM - FIST_BACK));
    m.append(&fist.with_color(GLOVE_COLOR));
    m
}

/// Both arms posed with the wheel at `steering_wheel_angle`, merged into
/// one mesh in the ground frame (the coarser levels of detail): the upper
/// arms in the sleeve colour.
pub fn merged(steering_wheel_angle: f64, detail: Detail) -> Mesh {
    let (upper, fore) = (upper_arm(detail).with_color(SLEEVE_COLOR), forearm(detail));
    let mut m = Mesh::new();
    for a in pose(steering_wheel_angle) {
        m.append(&upper.clone().transformed(a.upper_arm(), a.shoulder));
        m.append(&fore.clone().transformed(a.forearm, a.elbow));
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cockpit::{GRIP_RADIUS, WHEEL_CENTRE};
    use std::f64::consts::PI;

    /// Every steering angle the car can reach (its 200 deg lock), finely.
    fn angles() -> impl Iterator<Item = f64> {
        (-70..=70).map(|k| f64::from(k) * 0.05)
    }

    #[test]
    fn meshes_are_closed_with_unit_outward_normals() {
        for detail in [FULL, MID] {
            for (name, m) in [("upper arm", upper_arm(detail)), ("forearm", forearm(detail)), ("merged", merged(0.7, detail))] {
                assert!(m.triangle_count() > 0, "{name}: empty");
                assert!(m.signed_volume() > 0.0, "{name} inside out");
                assert!(m.min_normal_agreement() > 0.0, "{name}: a normal points inwards");
                assert!(m.max_normal_length_error() < 1e-5, "{name}: normals not unit");
                assert_eq!(m.degenerate_triangles(), 0, "{name}: degenerate triangles");
                assert_eq!(m.open_edges(), 0, "{name}: not closed");
            }
        }
    }

    /// The bones keep their lengths, the hands stay on the rim and the
    /// shoulders stay on the driver (forward by at most a few cm) at every
    /// angle; the elbows point out and down.
    #[test]
    fn hands_stay_on_the_rim_with_arms_of_constant_length() {
        for a in angles() {
            let pose = wheel_pose(a);
            for (arm, side) in pose_of(a) {
                assert!(((arm.elbow - arm.shoulder).length() - UPPER_ARM).abs() < 1e-9, "upper arm at {a}");
                assert!(((arm.grip - arm.elbow).length() - FOREARM).abs() < 1e-9, "forearm at {a}");
                // On the rim's centreline circle.
                let local = pose.inverse_transform_point(arm.grip);
                assert!(local.x.abs() < 1e-9 && (local.y.hypot(local.z) - RIM_RADIUS).abs() < 1e-9, "grip off the rim at {a}");
                let home = Vec3::new(SHOULDER.x, side * SHOULDER.y, SHOULDER.z);
                let moved = arm.shoulder - home;
                assert!(moved.length() < 0.06 && moved.x >= -1e-12, "shoulder moved {moved:?} at {a}");
                // The elbow is outboard of the line from shoulder to grip
                // and, rising as it must to clear the cockpit's side, never
                // much above the shoulder.
                let mid = (arm.shoulder + arm.grip) * 0.5;
                assert!((arm.elbow.y - mid.y) * side > 0.0, "elbow at {:?} for {a}", arm.elbow);
                assert!(arm.elbow.z < arm.shoulder.z + 0.05, "elbow at {:?} for {a}", arm.elbow);
                // The forearm's frame: z to the grip, x along the rim.
                let z = arm.forearm.rotate(Vec3::Z);
                assert!((arm.elbow + z * FOREARM - arm.grip).length() < 1e-9);
                let along = pose.rotation.rotate(Vec3::Z);
                assert!(arm.forearm.rotate(Vec3::X).dot(along) > 0.0);
                assert!((arm.upper_arm().rotate(Vec3::Z) * UPPER_ARM + arm.shoulder - arm.elbow).length() < 1e-9);
            }
        }
        // Straight ahead: a quarter to three, level with the wheel's centre
        // in its plane, left hand left; within reach (the shoulders home).
        let [l, r] = pose(0.0);
        assert!((l.grip - (WHEEL_CENTRE + Vec3::new(0.0, RIM_RADIUS, 0.0))).length() < 1e-12);
        assert!((r.grip - (WHEEL_CENTRE - Vec3::new(0.0, RIM_RADIUS, 0.0))).length() < 1e-12);
        assert!((l.shoulder - SHOULDER).length() < 1e-12);
        // A quarter turn left takes the left hand to the bottom of the rim
        // and the right to the top.
        let [l, r] = pose(PI / 2.0);
        assert!(l.grip.z < WHEEL_CENTRE.z - 0.1 && r.grip.z > WHEEL_CENTRE.z + 0.1);
    }

    fn pose_of(a: f64) -> [(ArmPose, f64); 2] {
        let [l, r] = pose(a);
        [(l, 1.0), (r, -1.0)]
    }

    /// Shortest distance between segments pq and rs.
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

    /// The driver still sees the road over the cowl, every shift light and
    /// the whole dash past the arms and gloves with the wheel turned up to
    /// a sixth of a turn either way (beyond that a hand comes over the top
    /// of the rim, as it does in the car); the road at any angle.
    #[test]
    fn arms_keep_clear_of_the_drivers_view() {
        let eye = crate::cockpit::EYE;
        let fist = FIST.x.max(FIST.y).max(FIST.z);
        for a in angles() {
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
        // The fists hold the rim: its grip is inside them.
        const { assert!(FIST.x > GRIP_RADIUS && FIST.y > GRIP_RADIUS) };
    }

    /// The arms stay inside the cockpit's walls (inner faces 0.235 m out)
    /// below their tops, and clear of the driver's helmet.
    #[test]
    fn arms_fit_the_cockpit() {
        let (hc, hr) = crate::car_model::HELMET;
        for a in angles() {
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
}
