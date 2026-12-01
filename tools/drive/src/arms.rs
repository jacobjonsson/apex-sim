use apex_core::fmath::PortableMath;
use crate::body::{GripFit, Hold};
use crate::cockpit::WHEEL_CENTRE;
use crate::visual::{Piece, Reader};
use apex_core::math::{Mat3, Quat, Vec3};
use apex_render::gltf::Gltf;
use apex_render::mesh::{lathe, z_to};
use apex_render::{Mesh, MeshTextures};
use std::f64::consts::{FRAC_PI_2, PI};

pub const SHOULDER: Vec3 = Vec3::new(-0.44, 0.175, 0.635);
pub const UPPER_ARM: f64 = 0.30;
pub const FOREARM: f64 = 0.245;
pub const HAND: f64 = 0.085;
const MAX_REACH: f64 = 0.99;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArmSize {
    pub upper: f64,
    pub forearm: f64,
    pub hand: f64,
}

pub const STANDARD: ArmSize = ArmSize { upper: UPPER_ARM, forearm: FOREARM, hand: HAND };
const ELBOW_DOWN: f64 = 0.6;
const WALL_BLEND: f64 = 0.03;
const ELBOW_TUCK: f64 = 2.0;
const TUCK_STEPS: u32 = 64;
const WALL_SAMPLES: u32 = 32;
const COCKPIT_INNER: f64 = 0.235;
const COCKPIT_TOP: f64 = 0.56;

pub const REGRIP_STEP: f64 = 100.0 * PI / 180.0;
pub const REACH_UP: f64 = 60.0 * PI / 180.0;
pub const REGRIP_BLEND: f64 = 0.12;

const SHOULDER_R: f64 = 0.048;
const ELBOW_R: f64 = 0.042;
#[cfg(test)]
const FIST: Vec3 = Vec3::new(0.050, 0.050, 0.050);
const FOREARM_R: f64 = 0.044;

#[cfg(test)]
const SLEEVE_COLOR: [f32; 3] = [0.10, 0.10, 0.12];

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArmPose {
    pub shoulder: Vec3,
    pub elbow: Vec3,
    pub wrist: Vec3,
    pub grip: Vec3,
    pub forearm: Quat,
    pub hand: Quat,
}

impl ArmPose {
    pub fn upper_arm(&self) -> Quat {
        z_to((self.elbow - self.shoulder).try_normalize().unwrap_or(Vec3::Z))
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

fn grip(side: f64, rim_angle: f64, wheel_shift: Vec3, fit: GripFit, mount: Quat) -> (Vec3, Vec3, Vec3) {
    let (s, c) = rim_angle.psin_cos();
    let at = WHEEL_CENTRE + wheel_shift + mount.rotate(Vec3::new(fit.depth, fit.circle * s, fit.circle * c));
    let along = mount.rotate(Vec3::new(0.0, -c, s) * side);
    (at, along, mount.rotate(Vec3::new(0.0, s, c)))
}

pub fn pose(steering_wheel_angle: f64, hold: Hold, wheel_shift: Vec3, fit: GripFit, column: Quat) -> [ArmPose; 2] {
    pose_sized(steering_wheel_angle, hold, wheel_shift, fit, column, STANDARD)
}

pub fn pose_sized(steering_wheel_angle: f64, hold: Hold, wheel_shift: Vec3, fit: GripFit, column: Quat, size: ArmSize) -> [ArmPose; 2] {
    let wall = match hold {
        Hold::Shuffle => Wall::Raise,
        Hold::Grips { .. } => Wall::Tuck,
    };
    [1.0, -1.0].map(|side| arm(side, on_rim(side, steering_wheel_angle, hold), wheel_shift, fit, column, wall, size))
}

fn frame(x: Vec3, z: Vec3) -> Quat {
    Quat::from_mat3(&Mat3::from_rows(x, z.cross(x), z).transpose())
}

const WRIST_PASSES: usize = 6;
const REST_OUT: f64 = 10.0 * PI / 180.0;
const WRIST_EASY: f64 = 45.0 * PI / 180.0;
const WRIST_TURNS: f64 = 40.0 * PI / 180.0;

fn arm(side: f64, rim_angle: f64, wheel_shift: Vec3, fit: GripFit, column: Quat, wall: Wall, size: ArmSize) -> ArmPose {
    let (grip, along, out) = grip(side, rim_angle, wheel_shift, fit, column);
    let rest = column.rotate(Vec3::X) * REST_OUT.pcos() - out * REST_OUT.psin();
    let turned = along.cross(rest);
    let across = |from: Vec3, last: Vec3| {
        let v = grip - from;
        (v - along * v.dot(along)).try_normalize().unwrap_or(last)
    };
    let home = Vec3::new(SHOULDER.x, side * SHOULDER.y, SHOULDER.z);
    let mut facing = across(home, rest);
    for _ in 0..WRIST_PASSES {
        facing = across(reach(side, grip - facing * size.hand, Wall::Ignore, size).1, facing);
    }
    let facing = facing.dot(turned).patan2(facing.dot(rest));
    let t = ((facing.abs() - WRIST_EASY) / WRIST_TURNS + 0.5).clamp(0.0, 1.0);
    let (s, c) = (facing * t * t * (3.0 - 2.0 * t)).psin_cos();
    let hz = rest * c + turned * s;
    let wrist = grip - hz * size.hand;
    let (shoulder, elbow) = reach(side, wrist, wall, size);
    let z = (wrist - elbow) * (1.0 / size.forearm);
    let x = (along - z * along.dot(z)).try_normalize().unwrap_or_else(|| z.cross(Vec3::Y).try_normalize().unwrap_or(Vec3::X));
    ArmPose { shoulder, elbow, wrist, grip, forearm: frame(x, z), hand: frame(along, hz) }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Wall {
    Ignore,
    Raise,
    Tuck,
}

fn reach(side: f64, wrist: Vec3, wall: Wall, size: ArmSize) -> (Vec3, Vec3) {
    let ArmSize { upper, forearm, .. } = size;
    let mut shoulder = Vec3::new(SHOULDER.x, side * SHOULDER.y, SHOULDER.z);
    let most = MAX_REACH * (upper + forearm);
    let to_wrist = wrist - shoulder;
    let d = to_wrist.length();
    if d > most {
        shoulder = wrist - to_wrist * (most / d);
    }
    let d = (wrist - shoulder).length();
    let u = (wrist - shoulder) * (1.0 / d);
    let cos_a = ((upper * upper + d * d - forearm * forearm) / (2.0 * upper * d)).clamp(-1.0, 1.0);
    let elbow_at = |down: f64| {
        let pole = Vec3::new(0.0, side * down.pcos(), -down.psin());
        let v = (pole - u * pole.dot(u)).try_normalize().unwrap_or(Vec3::new(0.0, side, 0.0));
        shoulder + u * (upper * cos_a) + v * (upper * (1.0 - cos_a * cos_a).sqrt())
    };
    let free = elbow_at(ELBOW_DOWN);
    if wall == Wall::Ignore || inside_cockpit(shoulder, free, wrist, wall) {
        return (shoulder, free);
    }
    let fits = |d: f64| inside_cockpit(shoulder, elbow_at(d), wrist, wall);
    let edge = |mut fits_at: f64, mut fails_at: f64| {
        for _ in 0..24 {
            let mid = 0.5 * (fits_at + fails_at);
            if fits(mid) {
                fits_at = mid;
            } else {
                fails_at = mid;
            }
        }
        fits_at
    };
    if wall == Wall::Tuck {
        let step = |k: u32| ELBOW_DOWN + (ELBOW_TUCK - ELBOW_DOWN) * f64::from(k) / f64::from(TUCK_STEPS);
        return match (1..=TUCK_STEPS).find(|&k| fits(step(k))) {
            Some(k) => (shoulder, elbow_at(edge(step(k), step(k - 1)))),
            None => reach(side, wrist, Wall::Raise, size),
        };
    }
    let raised = elbow_at(edge(-FRAC_PI_2, ELBOW_DOWN));
    let t = (1.0 + within_the_sides(shoulder, free, wrist) / WALL_BLEND).clamp(0.0, 1.0);
    let w = t * t * (3.0 - 2.0 * t);
    let centre = shoulder + u * (upper * cos_a);
    let off = raised + (free - raised) * w - centre;
    let v = (off - u * off.dot(u)).try_normalize().unwrap_or(raised - centre);
    (shoulder, centre + v * (upper * (1.0 - cos_a * cos_a).sqrt()))
}

fn within_the_sides(shoulder: Vec3, elbow: Vec3, wrist: Vec3) -> f64 {
    (0..=WALL_SAMPLES)
        .map(|k| {
            let t = f64::from(k) / f64::from(WALL_SAMPLES);
            let upper = shoulder + (elbow - shoulder) * t;
            let fore = elbow + (wrist - elbow) * t;
            (COCKPIT_INNER - upper.y.abs() - (SHOULDER_R + (ELBOW_R - SHOULDER_R) * t)).min(COCKPIT_INNER - fore.y.abs() - FOREARM_R)
        })
        .fold(f64::MAX, f64::min)
}

fn inside_cockpit(shoulder: Vec3, elbow: Vec3, wrist: Vec3, wall: Wall) -> bool {
    let fits = |p: Vec3, r: f64| (wall == Wall::Raise && p.z - r >= COCKPIT_TOP) || p.y.abs() + r <= COCKPIT_INNER;
    (0..=WALL_SAMPLES).all(|k| {
        let t = f64::from(k) / f64::from(WALL_SAMPLES);
        fits(shoulder + (elbow - shoulder) * t, SHOULDER_R + (ELBOW_R - SHOULDER_R) * t) && fits(elbow + (wrist - elbow) * t, FOREARM_R)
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

const GLOVES: &[u8] = include_bytes!("../../../data/visual/gloves.glb");
pub const GLOVE_TUBE: f64 = 0.0125;
const FIT_NEAR: f64 = 0.035;
const FIT_FAR: f64 = 0.05;

#[cfg(test)]
pub fn forearm(detail: Detail) -> Mesh {
    limb(&[(0.0, 0.040), (0.06, ELBOW_R), (0.14, 0.036), (0.205, 0.030)], detail).with_color(SLEEVE_COLOR)
}

pub struct Gloves {
    pub hands: [Vec<Piece>; 2],
    pub sleeves: [Vec<Piece>; 2],
    pub textures: MeshTextures,
}

pub fn gloves(fit: GripFit) -> Result<Gloves, String> {
    let (hand, sleeve, textures) = read_gloves()?;
    Ok(Gloves { hands: both(&hand, |m| fitted(m, fit.tube)), sleeves: both(&sleeve, |m| m), textures })
}

fn read_gloves() -> Result<(Vec<Piece>, Vec<Piece>, MeshTextures), String> {
    let g = Gltf::parse_glb(GLOVES).map_err(|e| format!("gloves.glb: {e}"))?;
    let mut reader = Reader::new(&g);
    let hand = reader.part("hand", true)?.ok_or("gloves.glb: no hand node")?;
    let sleeve = reader.part("sleeve", true)?.ok_or("gloves.glb: no sleeve node")?;
    Ok((hand, sleeve, reader.textures))
}

fn both(left: &[Piece], f: impl Fn(Mesh) -> Mesh) -> [Vec<Piece>; 2] {
    let left: Vec<Piece> = left.iter().map(|p| Piece { mesh: f(p.mesh.clone()), ..*p }).collect();
    let right = left.iter().map(|p| Piece { mesh: mirrored_y(p.mesh.clone()), ..*p }).collect();
    [left, right]
}

fn fitted(mut mesh: Mesh, tube: f64) -> Mesh {
    let grow = tube - GLOVE_TUBE;
    for v in &mut mesh.vertices {
        let [x, y, z] = v.position.map(f64::from);
        let d = y.phypot(z);
        let t = ((FIT_FAR - d) / (FIT_FAR - FIT_NEAR)).clamp(0.0, 1.0);
        let k = if d > 1e-9 { (d + grow * t * t * (3.0 - 2.0 * t)) / d } else { 1.0 };
        v.position = [x as f32, (y * k) as f32, (z * k) as f32];
    }
    mesh
}

#[cfg(test)]
fn test_gloves() -> &'static (Vec<Piece>, Vec<Piece>, MeshTextures) {
    static GLOVES_READ: std::sync::OnceLock<(Vec<Piece>, Vec<Piece>, MeshTextures)> = std::sync::OnceLock::new();
    GLOVES_READ.get_or_init(|| read_gloves().unwrap())
}

#[cfg(test)]
fn merged_pieces(pieces: &[Piece]) -> Mesh {
    let mut m = Mesh::new();
    for p in pieces {
        m.append(&p.mesh);
    }
    m
}

#[cfg(test)]
pub fn glove(side: f64, fit: GripFit) -> Mesh {
    merged_pieces(&both(&test_gloves().0, |m| fitted(m, fit.tube))[usize::from(side < 0.0)])
}

#[cfg(test)]
pub fn sleeve(side: f64) -> Mesh {
    merged_pieces(&both(&test_gloves().1, |m| m)[usize::from(side < 0.0)])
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

#[cfg(test)]
pub fn forearm_right(detail: Detail) -> Mesh {
    mirrored_y(forearm(detail))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cockpit::{GRIP_RADIUS, RIM_RADIUS, wheel_mount, wheel_pose};
    use apex_core::math::Transform;

    const RIM: GripFit = GripFit { circle: RIM_RADIUS, depth: 0.0, tube: GRIP_RADIUS };

    const WRIST_MOST: f64 = 82.0;
    const LOCK_270: f64 = 1.5 * PI;

    struct Wheel {
        name: &'static str,
        hold: Hold,
        shift: Vec3,
        fit: GripFit,
        column: Quat,
        wrist_out_deg: f64,
    }

    impl Wheel {
        fn pose(&self, a: f64) -> [(ArmPose, f64); 2] {
            let [l, r] = pose(a, self.hold, self.shift, self.fit, self.column);
            [(l, 1.0), (r, -1.0)]
        }

        fn rim(&self, a: f64) -> Transform {
            Transform::new(WHEEL_CENTRE + self.shift, self.column * Quat::from_axis_angle(Vec3::X, -a))
        }
    }

    fn f4_model() -> Wheel {
        let pivot = Transform::new(Vec3::new(0.711, 0.0, 0.553), Quat::IDENTITY);
        let fit = GripFit { circle: 0.0959, depth: 0.0067, tube: 0.0122 };
        let body = f4().seated(Some(Vec3::new(0.321, 0.0, 0.723)), Some(pivot), Some(fit));
        Wheel { name: "the Tatuus model's wheel", hold: body.cockpit.hold(), shift: body.cockpit.wheel_shift(), fit: body.cockpit.grip(), column: body.cockpit.column(), wrist_out_deg: 20.0 }
    }

    fn wheels() -> [Wheel; 3] {
        let kit = f4();
        [
            Wheel { name: "the dash kit's rim", hold: Hold::Shuffle, shift: Vec3::ZERO, fit: RIM, column: wheel_mount(), wrist_out_deg: 20.0 },
            Wheel { name: "the display kit's grips", hold: kit.cockpit.hold(), shift: kit.cockpit.wheel_shift(), fit: kit.cockpit.grip(), column: kit.cockpit.column(), wrist_out_deg: 25.0 },
            f4_model(),
        ]
    }

    fn three_quarters_of_a_turn_each_way() -> impl Iterator<Item = f64> {
        let n = (LOCK_270 / 0.005).floor() as i32;
        (-n..=n).map(|k| f64::from(k) * 0.005)
    }

    #[test]
    fn nothing_pops_as_the_wheel_turns_three_quarters_of_a_turn_each_way() {
        for w in wheels() {
            let mut last: Option<[(ArmPose, f64); 2]> = None;
            for a in three_quarters_of_a_turn_each_way() {
                let now = w.pose(a);
                for (arm, _) in &now {
                    assert!(arm.hand.rotate(Vec3::Z).dot(arm.hand.rotate(Vec3::X)).abs() < 1e-9);
                    let wrist_side = (arm.wrist - arm.grip).dot(arm.hand.rotate(Vec3::X));
                    assert!(wrist_side.abs() < 1e-9, "{}: the wrist off the hand's plane at {a}", w.name);
                }
                if let Some(prev) = last {
                    for ((p, side), (n, _)) in prev.iter().zip(&now) {
                        let (wrist, elbow, hand) = ((p.wrist - n.wrist).length(), (p.elbow - n.elbow).length(), p.hand.angle_to(n.hand));
                        let sliding = w.hold == Hold::Shuffle && super::hand(*side, a).1 > 0.0;
                        let (most_wrist, most_hand) = if sliding { (0.02, 0.15) } else { (0.004, 0.02) };
                        assert!(wrist < most_wrist, "{}: side {side}'s wrist moved {wrist:.4} m at {a:.3}", w.name);
                        assert!(hand < most_hand, "{}: side {side}'s hand turned {hand:.4} rad at {a:.3}", w.name);
                        assert!(elbow < 0.01 + 2.0 * wrist, "{}: side {side}'s elbow jumped {elbow:.4} m at {a:.3}", w.name);
                    }
                }
                last = Some(now);
            }
        }
    }

    #[test]
    fn the_palm_and_thumb_hold_the_driver_side_of_the_grip() {
        for w in wheels() {
            for a in three_quarters_of_a_turn_each_way().step_by(5) {
                let rim = w.rim(a);
                let ahead = w.column.rotate(Vec3::X);
                for (arm, side) in w.pose(a) {
                    let to_grip = arm.hand.rotate(Vec3::Z);
                    assert!(to_grip.dot(ahead) > 0.4, "{}: side {side}'s wrist not behind its grip at {a:.2}: {to_grip:?}", w.name);
                    let local = rim.inverse_transform_point(arm.grip);
                    let radial = Vec3::new(0.0, local.y, local.z).try_normalize().unwrap();
                    let inward = rim.rotation.rotate(-radial) * side;
                    assert!(arm.hand.rotate(Vec3::Y).dot(inward) > 0.0, "{}: the palm the wrong side at {a}", w.name);
                    let bend = arm.forearm.rotate(Vec3::Z).dot(to_grip).clamp(-1.0, 1.0).pacos().to_degrees();
                    assert!(bend < WRIST_MOST, "{}: the wrist bent {bend:.0} deg at {a:.2}", w.name);
                }
            }
            let [(l, _), (r, _)] = w.pose(0.0);
            for (arm, side) in [(l, 1.0), (r, -1.0)] {
                let out = arm.hand.rotate(Vec3::Z).dot(w.rim(0.0).rotation.rotate(Vec3::Y) * side);
                assert!(out < 0.0 && out > -w.wrist_out_deg.to_radians().psin(), "{}: straight ahead side {side}'s wrist {:.0} deg outboard of its grip", w.name, -out.pasin().to_degrees());
            }
        }
    }

    fn merged(steering_wheel_angle: f64, detail: Detail) -> Mesh {
        merged_on(steering_wheel_angle, &wheels()[0], detail, true)
    }

    fn merged_on(steering_wheel_angle: f64, w: &Wheel, detail: Detail, gloved: bool) -> Mesh {
        let fit = w.fit;
        let mut m = Mesh::new();
        for (a, side) in w.pose(steering_wheel_angle) {
            m.append(&upper_arm(detail).transformed(a.upper_arm(), a.shoulder));
            if gloved {
                m.append(&sleeve(side).transformed(a.forearm, a.wrist));
                m.append(&glove(side, fit).transformed(a.hand, a.grip));
            } else {
                let forearm = if side > 0.0 { forearm(detail) } else { forearm_right(detail) };
                m.append(&forearm.transformed(a.forearm, a.elbow));
            }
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
            ("merged", merged_on(0.7, &wheels()[0], FULL, false)),
        ] {
            assert!(m.triangle_count() > 0, "{name}: empty");
            assert!(m.signed_volume() > 0.0, "{name} inside out");
            assert!(m.min_normal_agreement() > 0.0, "{name}: a normal points inwards");
            assert!(m.max_normal_length_error() < 1e-5, "{name}: normals not unit");
            assert_eq!(m.degenerate_triangles(), 0, "{name}: degenerate triangles");
            assert_eq!(m.open_edges(), 0, "{name}: not closed");
        }

        for side in [1.0, -1.0] {
            let g = glove(side, RIM);
            assert!(g.triangle_count() > 2000 && g.signed_volume() > 0.0, "side {side}: a glove, outside out");
            assert!(g.vertices.iter().all(|v| v.position.iter().chain(&v.normal).all(|c| c.is_finite())));
            let (lo, hi) = g.bounds();
            assert!(hi.x <= FIST.x && lo.x >= -FIST.x && hi.y <= FIST.y && lo.y >= -FIST.y, "side {side}: glove {lo:?} .. {hi:?}");
            assert!(hi.z <= FIST.z && lo.z > -HAND - 0.03, "side {side}: the hand from its wrist to the grip {lo:?} .. {hi:?}");
            let (lo, hi) = sleeve(side).bounds();
            assert!(lo.z > -FOREARM - 0.045 && hi.z < 0.01 && hi.z > -0.03, "side {side}: the sleeve from the elbow to the wrist {lo:?} .. {hi:?}");
        }
        const { assert!(FIST.x > GRIP_RADIUS && FIST.y > GRIP_RADIUS) };
    }

    #[test]
    fn the_glove_closes_round_the_grip_it_is_fitted_to() {
        for tube in [0.011, GLOVE_TUBE, GRIP_RADIUS, crate::cockpit::DISPLAY_GRIP_TUBE] {
            let g = glove(1.0, GripFit { tube, ..RIM });
            let pts: Vec<[f64; 3]> = g.vertices.iter().map(|v| v.position.map(f64::from)).collect();
            let near = pts.iter().filter(|p| p[0].abs() < 0.04).map(|p| p[1].phypot(p[2])).fold(f64::MAX, f64::min);
            assert!(near > tube && near < tube + 0.0005, "tube {tube}: the glove's nearest {near:.4} m from the grip's axis");
            for k in 0..12 {
                let b = f64::from(k) * PI / 12.0;
                let finger = pts.iter().filter(|p| p[0].abs() < 0.04 && (p[2].patan2(-p[1]) - b).abs() < PI / 24.0).map(|p| p[1].phypot(p[2])).fold(f64::MAX, f64::min);
                assert!(finger < tube + 0.003, "tube {tube}: the fingers {:.1} mm off the grip {:.0} deg round it", (finger - tube) * 1e3, b.to_degrees());
            }
            let covers = |a: f64| {
                pts.iter().any(|p| {
                    let (y, z) = (p[1], p[2]);
                    p[0].abs() < 0.03 && y.phypot(z) < tube + 0.012 && (z.patan2(-y) - a).abs() < 0.3
                })
            };
            let wrapped = (0..12).filter(|&k| covers(-PI + f64::from(k) * PI / 6.0)).count();
            assert!(wrapped >= 10, "tube {tube}: the glove covers {wrapped} of 12 sides of the grip");
        }
    }

    #[test]
    fn hands_stay_on_the_rim_with_arms_of_constant_length() {
        for a in angles() {
            let pose = wheel_pose(a);
            for (arm, side) in pose_of(a) {
                assert!(((arm.elbow - arm.shoulder).length() - UPPER_ARM).abs() < 1e-9, "upper arm at {a}");
                assert!(((arm.wrist - arm.elbow).length() - FOREARM).abs() < 1e-9, "forearm at {a}");
                assert!(((arm.grip - arm.wrist).length() - HAND).abs() < 1e-9, "hand at {a}");
                let local = pose.inverse_transform_point(arm.grip);
                assert!(local.x.abs() < 1e-9 && (local.y.phypot(local.z) - RIM_RADIUS).abs() < 1e-9, "grip off the rim at {local:?} at {a}");
                let home = Vec3::new(SHOULDER.x, side * SHOULDER.y, SHOULDER.z);
                let moved = arm.shoulder - home;
                assert!(moved.length() < 0.06 && moved.x >= -1e-12, "shoulder moved {moved:?} at {a}");
                let mid = (arm.shoulder + arm.grip) * 0.5;
                assert!((arm.elbow.y - mid.y) * side > 0.0, "elbow at {:?} for {a}", arm.elbow);
                assert!(arm.elbow.z < arm.shoulder.z + 0.07, "elbow at {:?} for {a}", arm.elbow);
                let z = arm.forearm.rotate(Vec3::Z);
                assert!((arm.elbow + z * FOREARM - arm.wrist).length() < 1e-9);
                let radial = Vec3::new(0.0, local.y, local.z) * (1.0 / RIM_RADIUS);
                let tangent = pose.rotation.rotate(Vec3::new(0.0, -radial.z, radial.y)) * side;
                assert!((arm.hand.rotate(Vec3::X).dot(tangent) - 1.0).abs() < 1e-9, "fist across the rim at {a}");
                let inward = pose.rotation.rotate(-radial) * side;
                assert!(arm.hand.rotate(Vec3::Y).dot(inward) > 0.0, "palm the wrong side at {a}");
                let bend = arm.forearm.rotate(Vec3::Z).dot(arm.hand.rotate(Vec3::Z)).clamp(-1.0, 1.0).pacos().to_degrees();
                assert!(bend < WRIST_MOST, "the wrist bent {bend:.0} deg at {a}");
                assert!((arm.upper_arm().rotate(Vec3::Z) * UPPER_ARM + arm.shoulder - arm.elbow).length() < 1e-9);
            }
        }
        let [l, r] = pose(0.0, Hold::Shuffle, Vec3::ZERO, RIM, wheel_mount());
        assert!((l.grip - (WHEEL_CENTRE + Vec3::new(0.0, RIM_RADIUS, 0.0))).length() < 1e-12);
        assert!((r.grip - (WHEEL_CENTRE - Vec3::new(0.0, RIM_RADIUS, 0.0))).length() < 1e-12);
        assert!((l.shoulder - SHOULDER).length() < 1e-12);
        assert!(l.hand.rotate(Vec3::X).z > 0.9 && r.hand.rotate(Vec3::X).z > 0.9, "fists up the rim");
        let [l, r] = pose(0.6, Hold::Shuffle, Vec3::ZERO, RIM, wheel_mount());
        assert!(l.grip.z < WHEEL_CENTRE.z - 0.05 && r.grip.z > WHEEL_CENTRE.z + 0.05);
    }

    fn pose_of(a: f64) -> [(ArmPose, f64); 2] {
        let [l, r] = pose(a, Hold::Shuffle, Vec3::ZERO, RIM, wheel_mount());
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
            assert!(through_the_wall(&m) < 1e-3, "an arm through the cockpit wall at {a}");
            for v in &m.vertices {
                let p = Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2]));
                assert!((p - hc).length() > hr, "arm in the helmet at {p:?} ({a})");
            }
        }
    }

    fn f4() -> crate::body::Body {
        crate::body::Body::parse(include_str!("../../../data/visual/bodies/f4.toml")).unwrap()
    }

    #[test]
    fn hands_hold_the_grips_of_a_wheel_with_grips_at_every_angle() {
        for w in wheels().into_iter().skip(1) {
            let (from, to) = w.hold.grips().unwrap();
            let middle = 0.5 * (from + to);
            for a in three_quarters_of_a_turn_each_way() {
                let rim = w.rim(a);
                for (arm, side) in w.pose(a) {
                    assert!(((arm.elbow - arm.shoulder).length() - UPPER_ARM).abs() < 1e-9, "{}: upper arm at {a}", w.name);
                    assert!(((arm.wrist - arm.elbow).length() - FOREARM).abs() < 1e-9, "{}: forearm at {a}", w.name);
                    assert!(((arm.grip - arm.wrist).length() - HAND).abs() < 1e-9, "{}: hand at {a}", w.name);
                    let local = rim.inverse_transform_point(arm.grip);
                    assert!((local.x - w.fit.depth).abs() < 1e-9 && (local.y.phypot(local.z) - w.fit.circle).abs() < 1e-9, "{}: grip off the grips at {local:?} at {a}", w.name);
                    let off_top = (side * local.y).patan2(local.z);
                    assert!((off_top - middle).abs() < 1e-9 && off_top > from && off_top < to, "{}: side {side} at {a}: {:.1} deg off the top", w.name, off_top.to_degrees());
                    let radial = Vec3::new(0.0, local.y, local.z) * (1.0 / local.y.phypot(local.z));
                    let tangent = rim.rotation.rotate(Vec3::new(0.0, -radial.z, radial.y)) * side;
                    assert!((arm.hand.rotate(Vec3::X).dot(tangent) - 1.0).abs() < 1e-9, "{}: fist across the grip at {a}", w.name);
                    let moved = arm.shoulder - Vec3::new(SHOULDER.x, side * SHOULDER.y, SHOULDER.z);
                    assert!(moved.length() < 0.06 && moved.x >= -1e-12, "{}: shoulder moved {moved:?} at {a}", w.name);
                }
            }
        }
    }

    fn through_the_wall(m: &Mesh) -> f64 {
        m.vertices
            .iter()
            .map(|v| Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2])))
            .filter(|p| p.z < COCKPIT_TOP)
            .map(|p| p.y.abs() - COCKPIT_INNER)
            .fold(0.0, f64::max)
    }

    #[test]
    fn arms_on_the_grips_keep_their_elbows_inside_the_cockpit() {
        let (hc, hr) = crate::car_model::HELMET;
        for w in wheels().into_iter().skip(1) {
            for a in three_quarters_of_a_turn_each_way().step_by(10) {
                let m = merged_on(a, &w, FULL, true);
                let past = through_the_wall(&m);
                assert!(past < 1e-3, "{}: an arm {:.1} mm through the cockpit wall at {a:.2}", w.name, past * 1e3);
                for v in &m.vertices {
                    let p = Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2]));
                    assert!((p - hc).length() > hr, "{}: arm in the helmet at {p:?} ({a})", w.name);
                }
            }
        }
    }
}
