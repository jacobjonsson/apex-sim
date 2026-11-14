//! The driver's arms and gloves: from the shoulders (on the torso,
//! `car_model::DRIVER`) to the steering wheel's rim, hands at a quarter to
//! three, following the wheel as it turns and shuffling round it past a
//! sixth of a turn.
//!
//! Each arm is two bones of fixed length (shoulder to elbow, elbow to the
//! middle of the grip) solved by two-bone inverse kinematics, the elbow
//! bending out and down. Where the grip is out of reach the shoulder comes
//! forward to it, as a driver's does, by at most a few centimetres.
//!
//! The hands shuffle (push-pull): each holds the rim while it stays in its
//! own comfortable stretch of it, on its own side of the wheel, and past
//! that end lets go and takes hold again further back ([`REGRIP_STEP`]
//! round the rim), sliding there off the rim over a few degrees of the
//! wheel's turn ([`REGRIP_BLEND`]). Where each hand is follows from the
//! steering-wheel angle alone (no state), so a replay or a posed shot
//! shows what the driving did; the two hands take hold again at different
//! angles (`regrips`), so one always holds on, and the arms never cross.
//!
//! Built in the car's ground frame (body axes, origin on the ground under
//! the CG at ride height) like the rest of the car. Each arm is two meshes,
//! the upper arm and the forearm with its glove (the right one the left
//! one's mirror image), so four draws per car in full detail; the coarser
//! levels merge them, straight ahead, into the body
//! (`car_model::lod_parts`). Rendering only.

use crate::cockpit::{GRIP_RADIUS, RIM_RADIUS, WHEEL_CENTRE, wheel_pose};
use apex_core::math::{Mat3, Quat, Vec3};
use apex_render::Mesh;
use apex_render::mesh::{LoftSection, lathe, loft, superellipse, z_to};
use std::f64::consts::{FRAC_PI_2, PI};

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

/// How far round the rim a hand moves back when it takes hold again
/// [rad]: each hand holds over this much of the wheel's turn.
pub const REGRIP_STEP: f64 = 100.0 * PI / 180.0;
/// How far a hand rides up the rim, from a quarter to three towards the
/// top, before it takes hold again further down [rad]; it rides down
/// [`REGRIP_STEP`] less than this. A hand that has just taken hold is
/// then at least 30 deg from the top, clear of the dash.
pub const REACH_UP: f64 = 60.0 * PI / 180.0;
/// Over how much of the wheel's turn a hand moves to its new hold [rad],
/// centred on the angle where it lets go.
pub const REGRIP_BLEND: f64 = 0.12;
/// How far a hand comes off the rim, towards the driver, half way to its
/// new hold [m].
const LIFT: f64 = 0.02;

/// The sleeve's largest radius on the upper arm (at the shoulder) and the
/// forearm (just past the elbow) [m]; the cockpit and sight-line checks
/// take each arm part as a tube this thick.
const SHOULDER_R: f64 = 0.048;
const ELBOW_R: f64 = 0.042;
/// The gloved hand's extent from the middle of the grip: half sizes along
/// the rim (fingers and thumb), across it and along the forearm [m].
#[cfg(test)]
const FIST: Vec3 = Vec3::new(0.050, 0.032, 0.054);
/// The forearm and the hand on it as a tube, for keeping the arm inside
/// the cockpit's sides [m].
const FOREARM_R: f64 = 0.044;

/// The suit's sleeves and the gloves (vertex colours of the forearm mesh).
pub const SLEEVE_COLOR: [f32; 3] = [0.10, 0.10, 0.12];
pub const GLOVE_COLOR: [f32; 3] = [0.17, 0.028, 0.024];
/// The glove's palm and finger grips: suede, a little darker.
const GRIP_COLOR: [f32; 3] = [0.10, 0.02, 0.018];

/// One arm posed: the shoulder (where it is reaching from), the elbow,
/// the grip (on the rim's centreline, unless the hand is moving to a new
/// hold) and the forearm's orientation (+z along it to the grip, +x along
/// the rim through the fist: up the rim for both hands at a quarter to
/// three; +y in towards the wheel's centre for the left hand, out for the
/// right, whose mesh is the left's mirror image).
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

/// Where a hand is on the rim: its angle round the rim as the driver sees
/// it (from the top, counter-clockwise, i.e. towards the driver's left,
/// positive) [rad], and how far through moving to a new hold (0 holding).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Hand {
    angle: f64,
    moving: f64,
}

/// The hand on `side` (+1 left, -1 right) with the wheel at
/// `steering_wheel_angle`. The left hand holds while it is between
/// [`REACH_UP`] above a quarter to three and `REGRIP_STEP - REACH_UP`
/// below it, and takes hold again [`REGRIP_STEP`] back round the rim when
/// the wheel turns it past either end; the right hand mirrors it.
fn hand(side: f64, steering_wheel_angle: f64) -> Hand {
    // The right hand at `a` is the left hand at `-a`, mirrored.
    let a = side * steering_wheel_angle;
    // Holds counted from straight ahead: the hand has moved back `k` steps.
    let x = (a + REACH_UP) / REGRIP_STEP;
    let n = x.round();
    let d = (x - n) * REGRIP_STEP;
    let h = 0.5 * REGRIP_BLEND;
    let (k, moving) = if d.abs() < h {
        let t = (d + h) / REGRIP_BLEND;
        (n - 1.0 + t * t * (3.0 - 2.0 * t), (PI * t).sin())
    } else {
        (x.floor(), 0.0)
    };
    Hand { angle: side * (FRAC_PI_2 + a - REGRIP_STEP * k), moving }
}

/// The steering-wheel angles [rad] at which the hand on `side` lets go
/// and takes hold again, within `lock` either way: it moves over
/// [`REGRIP_BLEND`] centred on each. Elsewhere it holds the rim and turns
/// with it.
#[cfg(test)]
pub fn regrips(side: f64, lock: f64) -> Vec<f64> {
    let n = (lock / REGRIP_STEP).ceil() as i32 + 1;
    (-n..=n).map(|k| side * (f64::from(k) * REGRIP_STEP - REACH_UP)).filter(|a| a.abs() <= lock).collect()
}

/// Where the hand on `side` holds the rim with the wheel at
/// `steering_wheel_angle` (ground frame), the rim's direction there (up
/// the rim at a quarter to three, for either hand) and how far through
/// moving to a new hold the hand is (0 holding).
fn grip(side: f64, steering_wheel_angle: f64) -> (Vec3, Vec3, f64) {
    let mount = wheel_pose(0.0).rotation;
    let h = hand(side, steering_wheel_angle);
    let (s, c) = h.angle.sin_cos();
    // The wheel's mounting frame: x along the column away from the
    // driver, y left, z up the rim's plane.
    let on_rim = WHEEL_CENTRE + mount.rotate(Vec3::new(0.0, RIM_RADIUS * s, RIM_RADIUS * c));
    let at = on_rim - mount.rotate(Vec3::X) * (LIFT * h.moving);
    let along = mount.rotate(Vec3::new(0.0, -c, s) * side);
    (at, along, h.moving)
}

/// Both arms, left then right, with the wheel at `steering_wheel_angle`
/// [rad] (ISO: positive turned left).
pub fn pose(steering_wheel_angle: f64) -> [ArmPose; 2] {
    [1.0, -1.0].map(|side| arm(side, steering_wheel_angle))
}

fn arm(side: f64, steering_wheel_angle: f64) -> ArmPose {
    let (grip, along, _) = grip(side, steering_wheel_angle);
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
        fits(shoulder + (elbow - shoulder) * t, SHOULDER_R + (ELBOW_R - SHOULDER_R) * t) && fits(elbow + (grip - elbow) * t, FOREARM_R)
    })
}

// ----------------------------------------------------------------- meshes

/// How finely the arms are built.
#[derive(Debug, Clone, Copy)]
pub struct Detail {
    /// Segments round the limbs.
    pub around: usize,
    /// Rings in each rounded end.
    pub cap: usize,
    /// Rings along a limb between its ends.
    pub along: usize,
    /// Four fingers round the rim and a thumb (else one curled band).
    pub fingers: bool,
}

pub const FULL: Detail = Detail { around: 16, cap: 4, along: 8, fingers: true };
pub const MID: Detail = Detail { around: 8, cap: 2, along: 3, fingers: false };

/// A rounded limb along +z: radius `keys` (z, r) eased between them,
/// rounded off past the first and last.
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
        profile.push([r0 * a.cos(), z0 + r0 * a.sin()]);
    }
    let m = detail.along.max(1) + 1;
    for k in 1..m {
        let z = z0 + (z1 - z0) * k as f64 / m as f64;
        profile.push([radius(z), z]);
    }
    for k in 0..=n {
        let a = FRAC_PI_2 * k as f64 / n as f64;
        profile.push([r1 * a.cos(), z1 + r1 * a.sin()]);
    }
    // The poles exactly on the axis.
    profile[0][0] = 0.0;
    let last = profile.len() - 1;
    profile[last][0] = 0.0;
    lathe(&profile, detail.around, false)
}

/// The upper arm: shoulder at the origin, elbow at +z [`UPPER_ARM`]; the
/// sleeve full over the shoulder and biceps, slimmer to the elbow.
pub fn upper_arm(detail: Detail) -> Mesh {
    limb(&[(0.0, SHOULDER_R), (0.11, 0.047), (0.20, 0.045), (UPPER_ARM, 0.040)], detail)
}

/// The glove's cuff (gauntlet) from where it covers the sleeve to the
/// wrist [m from the elbow].
const CUFF: (f64, f64) = (0.185, 0.262);

/// Turns the frame the fingers are built in (x out from the rim, y along
/// the forearm, z along the rim) into the forearm's (x along the rim, y
/// across, z along the forearm), the rim's middle at the origin.
fn rim_frame() -> Quat {
    Quat::from_mat3(&Mat3::from_rows(Vec3::Y, Vec3::Z, Vec3::X).transpose())
}

/// A finger (or, without separate fingers, all four) curled round the rim
/// in the rim frame ([`rim_frame`]): `x` along the rim [m], `half_width`
/// along it, wrapping from the back of the hand round the rim's far side
/// to `end` [rad, round the rim from its outer side towards the forearm's
/// far end].
fn finger(x: f64, half_width: f64, end: f64, detail: Detail) -> Mesh {
    let thick = 0.0085;
    let r = GRIP_RADIUS + thick - 0.0008;
    let n = if detail.fingers { 8 } else { 6 };
    let outline = |scale: f64| superellipse(thick * scale, half_width * scale.sqrt(), 2.6, 8);
    let start = -0.6;
    let at = |b: f64| Vec3::new(-r * b.cos(), r * b.sin(), x);
    let mut sections: Vec<LoftSection> = (0..=n).map(|k| LoftSection { center: at(start + (end - start) * k as f64 / n as f64), outline: outline(1.0) }).collect();
    // A rounded fingertip, straight on from the last joint.
    let (s, c) = end.sin_cos();
    let ahead = Vec3::new(s, c, 0.0);
    for (dt, scale) in [(0.003, 0.8), (0.005, 0.45)] {
        sections.push(LoftSection { center: at(end) + ahead * dt, outline: outline(scale) });
    }
    loft(&sections, true)
}

/// The left forearm and glove: elbow at the origin, the grip's middle at
/// +z [`FOREARM`], the rim along x through it. The sleeve tapers from the
/// elbow to the wrist under the glove's flared cuff; the gloved hand
/// closes round the rim, the back of the hand on its outside (-y), four
/// fingers curled round its far side and the thumb along its near side,
/// pointing up the rim (+x). The sleeve and glove carry their colours as
/// vertex colours. The right forearm is its mirror image
/// ([`forearm_right`]).
pub fn forearm(detail: Detail) -> Mesh {
    let mut m = limb(&[(0.0, 0.040), (0.06, ELBOW_R), (0.14, 0.036), (0.205, 0.030)], detail).with_color(SLEEVE_COLOR);
    // The cuff, flared over the sleeve's end with a rolled edge, to the
    // wrist.
    let (c0, c1) = CUFF;
    let cuff = lathe(
        &[[0.0, c0], [0.036, c0], [0.0395, c0 + 0.004], [0.0385, c0 + 0.010], [0.033, c0 + 0.035], [0.0285, c1 - 0.008], [0.0275, c1], [0.0, c1]],
        detail.around,
        false,
    );
    m.append(&cuff.with_color(GLOVE_COLOR));
    // The back of the hand and the palm: from the wrist to the rim, on its
    // outer side.
    let back = lathe(&[[0.0, 0.0], [0.6, 0.003], [0.88, 0.012], [1.0, 0.030], [0.96, 0.052], [0.78, 0.066], [0.0, 0.074]], detail.around, false)
        .scaled(Vec3::new(0.038, 0.018, 1.0))
        .transformed(Quat::IDENTITY, Vec3::new(0.0, -0.012, c1 - 0.012));
    m.append(&back.with_color(GLOVE_COLOR));
    // Fingers round the rim: index (top) to little finger, the middle two
    // longest.
    let fingers: Vec<(f64, f64, f64)> = if detail.fingers {
        vec![(0.0255, 0.0082, 3.95), (0.0085, 0.0086, 4.1), (-0.0085, 0.0084, 4.0), (-0.0250, 0.0074, 3.75)]
    } else {
        vec![(0.0, 0.034, 3.9)]
    };
    let to_forearm = |mesh: Mesh| mesh.transformed(rim_frame(), Vec3::new(0.0, 0.0, FOREARM));
    for (x, w, end) in fingers {
        m.append(&to_forearm(finger(x, w, end, detail)).with_color(GRIP_COLOR));
    }
    // The thumb along the rim's near side, pointing up it (too small to
    // see in the distance).
    if !detail.fingers {
        return m;
    }
    let (a, b) = (Vec3::new(0.010, 0.002, FOREARM - 0.026), Vec3::new(0.040, 0.006, FOREARM - 0.022));
    let thumb = limb(&[(0.0, 0.0095), (0.02, 0.0088), ((b - a).length(), 0.0078)], Detail { along: 2, ..detail });
    m.append(&thumb.transformed(z_to((b - a).try_normalize().unwrap_or(Vec3::X)), a).with_color(GLOVE_COLOR));
    m
}

/// `mesh` mirrored in its y (wound and lit the right way out).
fn mirrored_y(mut mesh: Mesh) -> Mesh {
    for v in &mut mesh.vertices {
        v.position[1] = -v.position[1];
        v.normal[1] = -v.normal[1];
    }
    for t in mesh.indices.chunks_exact_mut(3) {
        t.swap(1, 2);
    }
    mesh
}

/// The right forearm and glove: the left one's mirror image (posed with
/// its +y out from the wheel's centre, see [`ArmPose`]).
pub fn forearm_right(detail: Detail) -> Mesh {
    mirrored_y(forearm(detail))
}

/// The forearm for the arm on `side` (+1 left, -1 right).
pub fn forearm_on(side: f64, detail: Detail) -> Mesh {
    if side > 0.0 { forearm(detail) } else { forearm_right(detail) }
}

/// Both arms posed with the wheel at `steering_wheel_angle`, merged into
/// one mesh in the ground frame (the coarser levels of detail): the upper
/// arms in the sleeve colour.
pub fn merged(steering_wheel_angle: f64, detail: Detail) -> Mesh {
    let upper = upper_arm(detail).with_color(SLEEVE_COLOR);
    let mut m = Mesh::new();
    for (a, side) in pose(steering_wheel_angle).into_iter().zip([1.0, -1.0]) {
        m.append(&upper.clone().transformed(a.upper_arm(), a.shoulder));
        m.append(&forearm_on(side, detail).transformed(a.forearm, a.elbow));
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every steering angle the car can reach (its 200 deg lock), finely.
    fn angles() -> impl Iterator<Item = f64> {
        (-700..=700).map(|k| f64::from(k) * 0.005)
    }

    const LOCK: f64 = 3.5;

    #[test]
    fn meshes_are_closed_with_unit_outward_normals() {
        for detail in [FULL, MID] {
            for (name, m) in [
                ("upper arm", upper_arm(detail)),
                ("forearm", forearm(detail)),
                ("right forearm", forearm_right(detail)),
                ("merged", merged(0.7, detail)),
            ] {
                assert!(m.triangle_count() > 0, "{name}: empty");
                assert!(m.signed_volume() > 0.0, "{name} inside out");
                assert!(m.min_normal_agreement() > 0.0, "{name}: a normal points inwards");
                assert!(m.max_normal_length_error() < 1e-5, "{name}: normals not unit");
                assert_eq!(m.degenerate_triangles(), 0, "{name}: degenerate triangles");
                assert_eq!(m.open_edges(), 0, "{name}: not closed");
            }
        }
        // The hand is inside its envelope round the grip, and holds the rim
        // (the rim's tube runs through the curled fingers).
        let (lo, hi) = forearm(FULL).bounds();
        assert!(hi.x <= FIST.x + 1e-6 && lo.x >= -FIST.x - 1e-6, "hand {lo:?} .. {hi:?}");
        assert!(hi.z <= FOREARM + FIST.y + 1e-6, "hand {hi:?}");
        const { assert!(FIST.x > GRIP_RADIUS && FIST.y > GRIP_RADIUS) };
    }

    /// The bones keep their lengths, the hands stay on the rim (but while
    /// moving to a new hold) and the shoulders stay on the driver (forward
    /// by at most a few cm) at every angle; the elbows point out and down.
    #[test]
    fn hands_stay_on_the_rim_with_arms_of_constant_length() {
        for a in angles() {
            let pose = wheel_pose(a);
            for (arm, side) in pose_of(a) {
                assert!(((arm.elbow - arm.shoulder).length() - UPPER_ARM).abs() < 1e-9, "upper arm at {a}");
                assert!(((arm.grip - arm.elbow).length() - FOREARM).abs() < 1e-9, "forearm at {a}");
                let local = pose.inverse_transform_point(arm.grip);
                let moving = hand(side, a).moving;
                if moving == 0.0 {
                    // On the rim's centreline circle.
                    assert!(local.x.abs() < 1e-9 && (local.y.hypot(local.z) - RIM_RADIUS).abs() < 1e-9, "grip off the rim at {a}");
                } else {
                    // Lifted towards the driver, over the rim.
                    assert!(local.x < 0.0 && local.x > -LIFT - 1e-9 && (local.y.hypot(local.z) - RIM_RADIUS).abs() < 1e-9, "grip at {local:?} at {a}");
                }
                let home = Vec3::new(SHOULDER.x, side * SHOULDER.y, SHOULDER.z);
                let moved = arm.shoulder - home;
                assert!(moved.length() < 0.06 && moved.x >= -1e-12, "shoulder moved {moved:?} at {a}");
                // The elbow is outboard of the line from shoulder to grip
                // and, rising as it must to clear the cockpit's side, never
                // much above the shoulder.
                let mid = (arm.shoulder + arm.grip) * 0.5;
                assert!((arm.elbow.y - mid.y) * side > 0.0, "elbow at {:?} for {a}", arm.elbow);
                assert!(arm.elbow.z < arm.shoulder.z + 0.05, "elbow at {:?} for {a}", arm.elbow);
                // The forearm's frame: z to the grip, x along the rim (up
                // it at a quarter to three, either hand), y in towards the
                // wheel's centre on the left, out on the right.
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
        // Straight ahead: a quarter to three, level with the wheel's centre
        // in its plane, left hand left; within reach (the shoulders home).
        let [l, r] = pose(0.0);
        assert!((l.grip - (WHEEL_CENTRE + Vec3::new(0.0, RIM_RADIUS, 0.0))).length() < 1e-12);
        assert!((r.grip - (WHEEL_CENTRE - Vec3::new(0.0, RIM_RADIUS, 0.0))).length() < 1e-12);
        assert!((l.shoulder - SHOULDER).length() < 1e-12);
        assert!(l.forearm.rotate(Vec3::X).z > 0.9 && r.forearm.rotate(Vec3::X).z > 0.9, "fists up the rim");
        // A tenth of a turn left (before either hand lets go) takes the
        // left hand down towards the bottom of the rim and the right up
        // towards the top.
        let [l, r] = pose(0.6);
        assert!(l.grip.z < WHEEL_CENTRE.z - 0.05 && r.grip.z > WHEEL_CENTRE.z + 0.05);
    }

    fn pose_of(a: f64) -> [(ArmPose, f64); 2] {
        let [l, r] = pose(a);
        [(l, 1.0), (r, -1.0)]
    }

    /// Hand over hand: each hand holds the rim (turning with it) except
    /// over [`REGRIP_BLEND`] round each of its regrip angles, where it moves
    /// back [`REGRIP_STEP`] along it, smoothly; never both hands at once.
    /// Each stays on its own side of the wheel, so the arms never cross,
    /// and the right hand mirrors the left.
    #[test]
    fn hands_take_hold_again_one_at_a_time() {
        let h = 0.5 * REGRIP_BLEND;
        let near = |side: f64, a: f64| regrips(side, LOCK + 1.0).iter().any(|r| (a - r).abs() < h);
        // Where each lets go: the left after turning 40 deg left or 60 deg
        // right, the right mirrored; the first ones more than a blend apart.
        let left = regrips(1.0, LOCK);
        let right = regrips(-1.0, LOCK);
        assert!(left.iter().any(|a| (a - 40f64.to_radians()).abs() < 1e-9) && left.iter().any(|a| (a + 60f64.to_radians()).abs() < 1e-9), "{left:?}");
        assert!(left.iter().all(|a| right.iter().all(|b| (a - b).abs() > REGRIP_BLEND + 0.1)), "{left:?} {right:?}");
        assert_eq!(left.len(), 4, "two regrips each way within the lock: {left:?}");
        let step = 0.0005;
        for k in -7000..=7000 {
            let a = f64::from(k) * step;
            let (l, r) = (hand(1.0, a), hand(-1.0, a));
            assert!(l.moving == 0.0 || r.moving == 0.0, "both hands off the rim at {a}");
            for (side, now) in [(1.0, l), (-1.0, r)] {
                assert_eq!(now.moving > 0.0, near(side, a), "side {side} at {a}: moving {}", now.moving);
                // Its own side of the wheel, short of the top and bottom.
                let from_top = side * now.angle;
                assert!(from_top > 20f64.to_radians() && from_top < 160f64.to_radians(), "side {side} at {a}: {:.1} deg", now.angle.to_degrees());
                // Continuous: holding, it turns with the rim; moving, it
                // slides back along it, fast but without a jump.
                let next = hand(side, a + step);
                let d = next.angle - now.angle;
                if now.moving == 0.0 && next.moving == 0.0 {
                    assert!((d - step).abs() < 1e-9, "side {side} slipped at {a}: {d}");
                } else {
                    assert!(d.abs() < 2.0 * REGRIP_STEP * step / REGRIP_BLEND, "side {side} jumped at {a}: {d}");
                }
            }
            // The right hand is the left one mirrored.
            let m = hand(1.0, -a);
            assert!((r.angle + m.angle).abs() < 1e-12 && r.moving == m.moving);
        }
        // Each hand comes back to where it was: a full step later it holds
        // the same spot on the screen.
        for a in [0.0, 0.3, -0.5] {
            assert!((hand(1.0, a).angle - hand(1.0, a + REGRIP_STEP).angle).abs() < 1e-9);
        }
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
    /// a sixth of a turn either way (beyond that a hand may come over the
    /// top of the rim, as it does in the car); the road at any angle.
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

    /// The arms stay inside the cockpit's walls (inner faces 0.235 m out)
    /// below their tops, and clear of the driver's helmet.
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
}
