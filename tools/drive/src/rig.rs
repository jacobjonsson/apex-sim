use crate::arms::{ArmPose, ArmSize};
use apex_core::fmath::PortableMath;
use crate::visual::{Reader, Shading};
use apex_anim::ik::any_perpendicular;
use apex_anim::{Cylinder, Phalanx, Pose, Skeleton, curl, look_rotation};
use apex_core::math::{Mat3, Quat, Transform, Vec3};
use apex_render::MeshTextures;
use apex_render::gltf::Gltf;
use apex_render::skin::{SkinBlend, SkinnedMesh};

pub const DRIVER_ARMS: &[u8] = include_bytes!("../../../data/visual/driver_arms.glb");
const RIG_FORWARD: Vec3 = Vec3::new(0.0, -1.0, 0.0);
const SIDES: [(&str, f64); 2] = [(".L", 1.0), (".R", -1.0)];
const FINGERS: [&str; 4] = ["index", "middle", "ring", "pinky"];
const PHALANX_R: [f64; 3] = [0.0105, 0.0095, 0.0088];
const THUMB_R: [f64; 3] = [0.013, 0.0115, 0.0105];
const DISTAL_OVER_MIDDLE: f64 = 0.75;
const FINGER_MOST: f64 = 110.0 * std::f64::consts::PI / 180.0;
const THUMB_MOST: [f64; 3] = [40.0 * std::f64::consts::PI / 180.0, 70.0 * std::f64::consts::PI / 180.0, 80.0 * std::f64::consts::PI / 180.0];
const CURL_STEPS: usize = 96;
const KNUCKLE_FLEX: f64 = 45.0 * std::f64::consts::PI / 180.0;
pub const BOUNDS: (Vec3, f64) = (Vec3::new(-0.17, 0.0, 0.6), 0.6);

#[derive(Debug, Clone)]
struct Side {
    upper: usize,
    fore: usize,
    hand: usize,
    hinge: Vec3,
    grip: Transform,
}

#[derive(Debug, Clone)]
pub struct Rig {
    pub skeleton: Skeleton,
    pub meshes: Vec<(SkinnedMesh, Shading)>,
    pub textures: MeshTextures,
    pub size: ArmSize,
    sides: [Side; 2],
    rest: Vec<Transform>,
    gripping: Pose,
}

#[derive(Debug, Clone)]
pub struct RigWork {
    pose: Pose,
    world: Vec<Transform>,
    pub skin: Vec<Transform>,
}

fn rigid(a: &apex_render::gltf::Affine) -> Transform {
    a.rigid()
}

fn frame(x: Vec3, z: Vec3) -> Quat {
    let z = z.try_normalize().unwrap_or(Vec3::Z);
    let x = (x - z * x.dot(z)).try_normalize().unwrap_or_else(|| any_perpendicular(z));
    let y = z.cross(x);
    Quat::from_mat3(&Mat3::from_rows(x, y, z).transpose()).normalized()
}

impl Rig {
    pub fn load(bytes: &[u8], tube: f64) -> Result<Rig, String> {
        let g = Gltf::parse_glb(bytes).map_err(|e| format!("driver rig: {e}"))?;
        let skin = g.skins.first().ok_or("driver rig: no skin")?;
        let joint_of = |node: usize| skin.joints.iter().position(|&j| j == node);
        let names = skin.joints.iter().map(|&j| g.nodes[j].name.clone()).collect();
        let parents: Vec<Option<usize>> = skin.joints.iter().map(|&j| g.nodes[j].parent.and_then(joint_of)).collect();
        let rest = skin.joints.iter().zip(&parents).map(|(&j, p)| if p.is_some() { rigid(&g.nodes[j].local) } else { rigid(&g.world(j)) }).collect();
        let inverse_bind = skin.inverse_bind.iter().map(rigid).collect();
        let skeleton = Skeleton::new(names, parents, rest, inverse_bind)?;
        let mut reader = Reader::new(&g);
        let mut meshes = Vec::new();
        for (k, n) in g.nodes.iter().enumerate() {
            if n.skin != Some(0) {
                continue;
            }
            for (mesh, influences, shading) in reader.skinned(k) {
                let m = SkinnedMesh { mesh, influences, joint_count: skeleton.len(), blend: SkinBlend::DualQuaternion, bounds: BOUNDS };
                m.check()?;
                meshes.push((m, shading));
            }
        }
        if meshes.is_empty() {
            return Err("driver rig: no skinned meshes".into());
        }
        let mut rest = vec![Transform::IDENTITY; skeleton.len()];
        skeleton.world(&skeleton.rest_pose(), &mut rest);
        let find = |name: &str| skeleton.find(name).ok_or_else(|| format!("driver rig: no joint {name}"));
        let at = |name: &str| -> Result<Vec3, String> { Ok(rest[find(name)?].translation) };
        let mut gripping = skeleton.rest_pose();
        let mut world = rest.clone();
        let mut sides = Vec::new();
        let mut size = None;
        for (suffix, sign) in SIDES {
            let j = |n: &str| find(&format!("{n}{suffix}"));
            let p = |n: &str| at(&format!("{n}{suffix}"));
            let (shoulder, elbow, wrist) = (p("upper_arm")?, p("forearm")?, p("hand")?);
            let (index, pinky, middle) = (p("index_1")?, p("pinky_1")?, p("middle_1")?);
            let across = (index - pinky).try_normalize().ok_or("driver rig: index and pinky knuckles meet")?;
            let along_hand = (middle - wrist).try_normalize().ok_or("driver rig: the hand has no length")?;
            let palm = along_hand.cross(across).try_normalize().ok_or("driver rig: the knuckles lie along the hand")? * sign;
            let proximal = (p("middle_2")? - middle).length();
            let rho = PHALANX_R[0] + tube;
            let reach = rho.phypot(0.5 * proximal);
            let towards_bar = KNUCKLE_FLEX + rho.patan2(0.5 * proximal);
            let centre = (index + pinky) * 0.5 + (along_hand * towards_bar.pcos() + palm * towards_bar.psin()) * reach;
            let grip = Transform::new(centre, frame(across, centre - wrist));
            let hinge = (elbow - shoulder).cross(RIG_FORWARD).try_normalize().ok_or("driver rig: the upper arm points forward")?;
            size.get_or_insert(ArmSize { upper: (elbow - shoulder).length(), forearm: (wrist - elbow).length(), hand: (centre - wrist).length() });
            let cylinder = Cylinder { point: centre, axis: grip.rotation.rotate(Vec3::X), radius: tube };
            for name in FINGERS {
                let chain = [j(&format!("{name}_1"))?, j(&format!("{name}_2"))?, j(&format!("{name}_3"))?];
                let bones = PHALANX_R.map(|radius| (radius, FINGER_MOST));
                close(&skeleton, &mut gripping, &mut world, chain, &bones, palm, &cylinder);
            }
            let thumb = [j("thumb_1")?, j("thumb_2")?, j("thumb_3")?];
            let base = world[thumb[0]].translation;
            let towards = {
                let v = centre - base;
                (v - cylinder.axis * v.dot(cylinder.axis)).try_normalize().unwrap_or(palm)
            };
            let bones = [(THUMB_R[0], THUMB_MOST[0]), (THUMB_R[1], THUMB_MOST[1]), (THUMB_R[2], THUMB_MOST[2])];
            close(&skeleton, &mut gripping, &mut world, thumb, &bones, towards, &cylinder);
            sides.push(Side { upper: j("upper_arm")?, fore: j("forearm")?, hand: j("hand")?, hinge, grip });
        }
        let sides: [Side; 2] = sides.try_into().map_err(|_| "driver rig: two sides")?;
        let size = size.ok_or("driver rig: no arm")?;
        Ok(Rig { skeleton, meshes, textures: reader.textures, size, sides, rest, gripping })
    }

    pub fn work(&self) -> RigWork {
        let n = self.skeleton.len();
        RigWork { pose: self.gripping.clone(), world: vec![Transform::IDENTITY; n], skin: vec![Transform::IDENTITY; n] }
    }

    pub fn pose(&self, arms: &[ArmPose; 2], at: Vec3, work: &mut RigWork) {
        let s = &self.skeleton;
        work.pose.local.copy_from_slice(&self.gripping.local);
        s.world(&work.pose, &mut work.world);
        for (side, arm) in self.sides.iter().zip(arms) {
            let (shoulder, elbow, wrist) = (arm.shoulder + at, arm.elbow + at, arm.wrist + at);
            let upper_dir = elbow - shoulder;
            let fore_dir = wrist - elbow;
            let hinge = upper_dir.cross(fore_dir).try_normalize().unwrap_or(side.hinge);
            let rest_upper = self.rest[side.fore].translation - self.rest[side.upper].translation;
            let rest_fore = self.rest[side.hand].translation - self.rest[side.fore].translation;
            let upper = Transform::new(shoulder, look_rotation(rest_upper, side.hinge, upper_dir, hinge) * self.rest[side.upper].rotation);
            set_world(s, &mut work.pose, &mut work.world, side.upper, upper);
            let fore = Transform::new(elbow, look_rotation(rest_fore, side.hinge, fore_dir, hinge) * self.rest[side.fore].rotation);
            set_world(s, &mut work.pose, &mut work.world, side.fore, fore);
            let hand = Transform::new(arm.grip + at, arm.hand) * side.grip.inverse() * self.rest[side.hand];
            set_world(s, &mut work.pose, &mut work.world, side.hand, hand);
        }
        s.skinning(&work.world, &mut work.skin);
    }

    #[cfg(test)]
    fn world_of(&self, work: &RigWork, name: &str) -> Transform {
        work.world[self.skeleton.find(name).unwrap()]
    }
}

fn set_world(s: &Skeleton, pose: &mut Pose, world: &mut [Transform], joint: usize, t: Transform) {
    pose.local[joint] = match s.parent(joint) {
        Some(p) => world[p].inverse() * t,
        None => t,
    };
    s.update_below(pose, world, joint);
}

fn close(s: &Skeleton, pose: &mut Pose, world: &mut [Transform], chain: [usize; 3], bones: &[(f64, f64); 3], towards: Vec3, grip: &Cylinder) {
    let p: Vec<Vec3> = chain.iter().map(|&j| world[j].translation).collect();
    let last = p[2] - p[1];
    let tip = p[2] + last * DISTAL_OVER_MIDDLE;
    let joints = [p[0], p[1], p[2], tip];
    let dir = (p[1] - p[0]).try_normalize().unwrap_or(Vec3::X);
    let axis = dir.cross(towards).try_normalize().unwrap_or_else(|| any_perpendicular(dir));
    let phalanges = bones.map(|(radius, most)| Phalanx { axis, radius, most });
    let angles = curl(&joints, &phalanges, grip, CURL_STEPS);
    let mut turned = Quat::IDENTITY;
    for (&j, angle) in chain.iter().zip(angles) {
        let q = Quat::from_axis_angle(turned.rotate(axis), angle);
        let rotation = q * world[j].rotation;
        s.set_world_rotation(pose, world, j, rotation);
        turned = q * turned;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::arms;
    use crate::body::Body;
    use crate::cockpit::GRIP_RADIUS;

    fn rig() -> Rig {
        Rig::load(DRIVER_ARMS, GRIP_RADIUS).unwrap()
    }

    #[test]
    fn the_rig_reads_with_its_arms_hands_and_fingers() {
        let r = rig();
        for side in [".L", ".R"] {
            for name in ["upper_arm", "forearm", "hand", "thumb_3", "index_3", "middle_3", "ring_3", "pinky_3"] {
                assert!(r.skeleton.find(&format!("{name}{side}")).is_some(), "{name}{side}");
            }
        }
        assert_eq!(r.meshes.len(), 4, "a sleeve and a glove a side");
        let ArmSize { upper, forearm, hand } = r.size;
        assert!((0.26..0.34).contains(&upper) && (0.19..0.27).contains(&forearm) && (0.06..0.11).contains(&hand), "{:?}", r.size);
    }

    #[test]
    fn the_fingers_close_round_the_grip() {
        let r = rig();
        let mut work = r.work();
        work.pose.local.copy_from_slice(&r.gripping.local);
        r.skeleton.world(&work.pose, &mut work.world);
        for (side, (suffix, _)) in r.sides.iter().zip(SIDES) {
            let grip = Cylinder { point: side.grip.translation, axis: side.grip.rotation.rotate(Vec3::X), radius: GRIP_RADIUS };
            for name in FINGERS {
                let p: Vec<Vec3> = (1..=3).map(|k| r.world_of(&work, &format!("{name}_{k}{suffix}")).translation).collect();
                for (k, (a, b)) in p.iter().zip(&p[1..]).enumerate() {
                    let gap = grip.distance_to_segment(*a, *b) - GRIP_RADIUS - PHALANX_R[k];
                    assert!(gap > -1e-6 && gap < 0.012, "{name}{suffix} bone {k} is {:.1} mm off the grip", gap * 1e3);
                }
            }
        }
    }

    #[test]
    fn the_bones_follow_the_arms_and_hold_the_grip() {
        let r = rig();
        for body in [Body::parse(include_str!("../../../data/visual/bodies/f4.toml")).unwrap(), Body::standard()] {
            follow(&r, &body);
        }
    }

    fn follow(r: &Rig, body: &Body) {
        let c = &body.cockpit;
        let mut work = r.work();
        let mut last: Option<Vec<Transform>> = None;
        for k in -300..=300 {
            let a = f64::from(k) * 0.015;
            let arms = arms::pose_sized(a, c.hold(), c.wheel_shift(), c.grip(), c.column(), r.size);
            r.pose(&arms, body.driver.at(), &mut work);
            for (side, (arm, (suffix, _))) in r.sides.iter().zip(arms.iter().zip(SIDES)) {
                let w = |n: &str| r.world_of(&work, &format!("{n}{suffix}"));
                let at = body.driver.at();
                assert!((w("upper_arm").translation - arm.shoulder - at).length() < 1e-9);
                assert!((w("forearm").translation - arm.elbow - at).length() < 1e-9, "the elbow where the arm's IK put it at {a}");
                assert!((w("hand").translation - arm.wrist - at).length() < 1e-6, "the wrist where the arm's IK put it at {a}");
                let grip = work.world[side.hand] * r.rest[side.hand].inverse() * side.grip;
                assert!((grip.translation - arm.grip - at).length() < 1e-6 && grip.rotation.dot(arm.hand).abs() > 1.0 - 1e-9, "the hand holds its grip at {a}");
            }
            assert!(work.skin.iter().all(|t| t.translation.x.is_finite() && (t.rotation.dot(t.rotation) - 1.0).abs() < 1e-9));
            for (m, _) in &r.meshes {
                let mut out = Vec::new();
                apex_render::skin::skin_vertices(m, &work.skin, &mut out);
                let far = out.iter().map(|v| (Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2])) - (BOUNDS.0 + body.driver.at())).length()).fold(0.0, f64::max);
                assert!(far < BOUNDS.1, "the arms reach {far:.2} m from their bounds' centre at {a}");
            }
            if let Some(prev) = &last {
                let jump = prev.iter().zip(&work.world).map(|(p, n)| (p.translation - n.translation).length()).fold(0.0, f64::max);
                assert!(jump < 0.03 || c.hold() == crate::body::Hold::Shuffle, "a joint jumped {jump:.3} m at {a}");
            }
            last = Some(work.world.clone());
        }
    }
}
