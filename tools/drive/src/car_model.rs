use apex_core::fmath::PortableMath;
use crate::body::{Body, Finish, GripFit, LiveryPlaces, Part as BodyPart, Plate, RearSpring, Rims, Tubes, Wing};
use crate::livery::{WEAR_LAYER, paint_material, suit_material, tire_material};
use crate::skin::{self, Layout};
use crate::cockpit::CockpitDraw;
use crate::visual::{Mark, MirrorFace, Shading, VisualModel, WheelDisplay};
#[cfg(windows)]
use crate::visual::Piece;
use crate::scene::{Snapshot, WheelState};
use apex_core::math::{Mat3, Quat, Transform, Vec3};
use apex_render::mesh::{LoftSection, TireShape, cuboid, lathe, lathe_uv, loft, loft_uv, sphere, superellipse, tube, z_to};
use apex_render::{GrainAxis, Material, Mesh, MeshId, MeshInstance, MeshTextures, MeshVertex, Mirror, TextureLayers};
#[cfg(windows)]
use apex_render::{MeshPacker, PackedMeshes, PackedSkin, Renderer, UploadedMeshTextures};
use crate::rig::{Rig, RigWork};
use apex_render::skin::SkinPose;
use apex_vehicle::CarDefinition;
use apex_vehicle::suspension::{CornerKinematics, LinkagePoints, SolvedLinkage};
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

pub const BLUR_FROM: f64 = 0.12;

const SECTION_OVER_TREAD: f64 = 1.09;

pub const HELMET: (Vec3, f64) = (Vec3::new(-0.40, 0.0, 0.84), 0.125);

const PAINT: Material = Material::paint([0.02, 0.11, 0.42], 0.35);
const DARK: Material = Material::glossy([0.025, 0.025, 0.028], 0.75);
const FRAME: Material = Material::metal([0.55, 0.56, 0.58], 0.35);
const CASTING: Material = Material::metal([0.42, 0.42, 0.40], 0.55);
const EXHAUST: Material = Material::metal([0.50, 0.42, 0.34], 0.45);
const KIT: Material = Material::carbon([0.03, 0.03, 0.035], 0.3);
const VISOR: Material = Material::glossy([0.012, 0.012, 0.015], 0.04);
const SUIT: Material = Material::glossy([0.10, 0.10, 0.12], 0.85);
const SEAT: Material = Material::carbon([0.045, 0.045, 0.05], 0.4);
const LAMP: Material = Material::glossy([0.30, 0.01, 0.01], 0.2);
const LAMP_LIT: Material = Material::emissive([3.0, 0.06, 0.02]);
const GLASS: Material = Material::metal([0.10, 0.10, 0.11], 0.3);
const ALLOY: Material = Material::metal([0.62, 0.63, 0.66], 0.3);
const RIM: Material = Material::turned([0.62, 0.63, 0.66], 0.3).grain_about(GrainAxis::Y);
const ARM: Material = Material::brushed([0.60, 0.60, 0.62], 0.3);
const JOINT: Material = Material::metal([0.60, 0.60, 0.62], 0.3);
const SPRING: Material = Material::glossy([0.85, 0.55, 0.03], 0.3);
const DAMPER: Material = Material::glossy([0.06, 0.06, 0.07], 0.35);
const ROD: Material = Material::metal([0.85, 0.85, 0.88], 0.15);
const DISC: Material = Material::turned([0.30, 0.30, 0.31], 0.5);

#[derive(Debug, Clone)]
pub struct CarModel {
    pub axle_x: [f64; 2],
    pub track: [f64; 2],
    pub cg_height: f64,
    pub tires: [TireShape; 2],
    pub radius: [f64; 2],
    kinematics: [CornerKinematics; 4],
    pivots: [Option<[[Vec3; 2]; 2]>; 4],
    caster: f64,
    pub visual: Option<std::path::PathBuf>,
    pub body: Arc<Body>,
}

fn side(corner: usize) -> f64 {
    if corner.is_multiple_of(2) { 1.0 } else { -1.0 }
}

impl CarModel {
    pub fn new(def: &CarDefinition) -> Result<Self, String> {
        let body = Body::for_car(def.visual_body.as_deref())?;
        let p = &def.params;
        let wb = p.geometry.wheelbase;
        let rim_radius = body.rims.radius();
        let tire = |t: &apex_tire::Tire| {
            let tread = if t.structure.tread_width > 0.0 { t.structure.tread_width } else { 0.16 };
            TireShape { outer_radius: t.mf.unloaded_radius, rim_radius, width: SECTION_OVER_TREAD * tread }
        };
        let kin = |front: bool, left: bool| def.axle_geometry(front).corner(front, left);
        Ok(Self {
            axle_x: [wb * (1.0 - p.mass.weight_front), -wb * p.mass.weight_front],
            track: [p.geometry.track_front, p.geometry.track_rear],
            cg_height: p.mass.cg_height,
            tires: [tire(&def.front_tire), tire(&def.rear_tire)],
            radius: [
                def.front_tire.loaded_radius(def.static_load(true)),
                def.rear_tire.loaded_radius(def.static_load(false)),
            ],
            kinematics: [kin(true, true), kin(true, false), kin(false, true), kin(false, false)],
            pivots: [(true, true), (true, false), (false, true), (false, false)].map(|(front, left)| {
                def.axle_geometry(front).hardpoints(front).ok().flatten().map(|h| h.chassis_pivots(left))
            }),
            caster: p.steering.caster_deg.to_radians(),
            visual: def.visual_model.clone(),
            body: Arc::new(body),
        })
    }

    pub fn design_patch(&self, corner: usize) -> Vec3 {
        let a = corner / 2;
        Vec3::new(self.axle_x[a], side(corner) * 0.5 * self.track[a], 0.0)
    }

    fn linkage(&self, corner: usize, travel: f64) -> LinkagePoints {
        if let Some(p) = self.kinematics[corner].linkage_points(travel) {
            return p;
        }
        let (s, r) = (side(corner), self.radius[corner / 2]);
        LinkagePoints {
            lower_pivot: (-s * 0.50, 0.11),
            upper_pivot: (-s * 0.42, 0.33),
            lower_ball_joint: (-s * 0.04, 0.11 + travel),
            upper_ball_joint: (-s * 0.07, 0.35 + travel),
            wheel_centre: (0.0, r + travel),
        }
    }

    pub fn wheel_pose(&self, corner: usize, w: &WheelState) -> Transform {
        let (centre, upright) = self.hub(corner, w);
        let flip = if side(corner) > 0.0 { Quat::IDENTITY } else { Quat::from_axis_angle(Vec3::Z, PI) };
        Transform::new(centre, upright * Quat::from_axis_angle(Vec3::Y, w.spin) * flip)
    }

    fn hub(&self, corner: usize, w: &WheelState) -> (Vec3, Quat) {
        let r = self.radius[corner / 2];
        let pose = self.kinematics[corner].pose(w.travel);
        let patch = self.design_patch(corner) + pose.contact;
        let centre = patch + Vec3::new(0.0, w.camber.psin(), w.camber.pcos()) * r;
        let steer = Quat::from_axis_angle(Vec3::Z, w.steer);
        let pivot = if corner < 2 { self.kingpin_at(corner, w.travel, centre.z) } else { centre };
        let centre = pivot + steer.rotate(centre - pivot);
        (centre, steer * Quat::from_axis_angle(Vec3::X, -w.camber))
    }

    fn solved(&self, corner: usize, w: &WheelState) -> Option<SolvedLinkage> {
        let k = &self.kinematics[corner];
        let rack = if corner < 2 { rack_for_steer(k, w.travel, w.steer) } else { 0.0 };
        k.solved_linkage(w.travel, rack)
    }

    fn ball_joints(&self, corner: usize, travel: f64) -> (Vec3, Vec3) {
        if let Some(l) = self.kinematics[corner].solved_linkage(travel, 0.0) {
            let d = self.design_patch(corner);
            return (d + l.lower_ball_joint, d + l.upper_ball_joint);
        }
        let lp = self.linkage(corner, travel);
        let d = self.design_patch(corner);
        let x = d.x + self.kinematics[corner].pose(travel).contact.x;
        let lbj = Vec3::new(x, d.y + lp.lower_ball_joint.0, lp.lower_ball_joint.1);
        let mut ubj = Vec3::new(x, d.y + lp.upper_ball_joint.0, lp.upper_ball_joint.1);
        if corner < 2 {
            ubj.x -= (ubj.z - lbj.z) * self.caster.ptan();
        }
        (lbj, ubj)
    }

    fn kingpin_at(&self, corner: usize, travel: f64, z: f64) -> Vec3 {
        let (l, u) = self.ball_joints(corner, travel);
        l + (u - l) * ((z - l.z) / (u.z - l.z))
    }

    pub fn corner_parts(&self, corner: usize, wheels: &[WheelState; 4]) -> CornerParts {
        let w = &wheels[corner];
        let (a, s) = (corner / 2, side(corner));
        let front = a == 0;
        let ax = self.axle_x[a];
        let d = self.design_patch(corner);
        let lp = self.linkage(corner, w.travel);
        let (lbj, ubj) = self.ball_joints(corner, w.travel);
        let lower_in = Vec3::new(ax, d.y + lp.lower_pivot.0, lp.lower_pivot.1);
        let upper_in = Vec3::new(ax, d.y + lp.upper_pivot.0, lp.upper_pivot.1);
        let (spread_lower, spread_upper) = if front { (0.17, 0.13) } else { (0.20, 0.14) };
        let mut links = Fixed::new(Link { a: Vec3::ZERO, b: Vec3::ZERO, radius: 0.0, part: Part::Arm });
        let mut joints = Fixed::new((Vec3::ZERO, 0.0));
        let solved = self.solved(corner, w);
        let tie_rod = solved.map(|l| (d + l.tie_rod[0], d + l.tie_rod[1]));
        let mut link = |a: Vec3, b: Vec3, radius: f64, part: Part| links.push(Link { a, b, radius, part });
        let spread = |inner: Vec3, dx: f64| [inner + Vec3::new(dx, 0.0, 0.0), inner - Vec3::new(dx, 0.0, 0.0)];
        let pivots = match (&solved, self.pivots[corner]) {
            (Some(_), Some(p)) => p.map(|arm| arm.map(|pivot| d + pivot)),
            _ => [spread(lower_in, spread_lower), spread(upper_in, spread_upper)],
        };

        for (bj, pivots) in [(lbj, pivots[0]), (ubj, pivots[1])] {
            for pivot in pivots {
                link(bj, pivot, 0.011, Part::Arm);
                link(pivot, Vec3::new(pivot.x, s * 0.10, pivot.z), 0.014, Part::Frame);
                joints.push((pivot, 0.018));
            }
            joints.push((bj, 0.026));
        }
        let (centre, upright) = self.hub(corner, w);
        let axis = self.kingpin_at(corner, w.travel, centre.z);
        link(lbj, ubj, 0.022, Part::Upright);
        link(axis, centre, 0.03, Part::Upright);
        let out = upright.rotate(Vec3::Y) * s;
        let disc = centre - out * 0.06;
        link(disc, disc + out * DISC_THICKNESS, DISC_RADIUS, Part::Disc);

        let mount = lbj + (lower_in - lbj) * 0.12 + Vec3::new(0.0, 0.0, 0.015);
        let rocker = |k: (f64, f64), lie: Lie, link: &mut dyn FnMut(Vec3, Vec3, f64, Part), joints: &mut Fixed<(Vec3, f64), CORNER_JOINTS>| {
            let k = (s * k.0, k.1);
            let (ra, rb) = (0.07, 0.06);
            let rest = self.linkage(corner, 0.0);
            let rest_mount = Vec3::new(ax, d.y + rest.lower_ball_joint.0, rest.lower_ball_joint.1);
            let rest_mount = rest_mount + (lower_in - rest_mount) * 0.12 + Vec3::new(0.0, 0.0, 0.015);
            let to_rest = unit2(sub2((rest_mount.y, rest_mount.z), k));
            let a0 = add2(k, scale2(rot2(to_rest, s * FRAC_PI_2), ra));
            let pushrod = len2(sub2(a0, (rest_mount.y, rest_mount.z)));
            let arm = circles(k, ra, (mount.y, mount.z), pushrod)
                .map(|[p, q]| if len2(sub2(p, a0)) <= len2(sub2(q, a0)) { p } else { q })
                .unwrap_or(a0);
            let b = add2(k, scale2(rot2(unit2(sub2(arm, k)), s * FRAC_PI_2), rb));
            let (k3, a3, b3) = (Vec3::new(ax, k.0, k.1), Vec3::new(ax, arm.0, arm.1), Vec3::new(ax, b.0, b.1));
            link(mount, a3, 0.009, Part::Rod);
            link(k3, a3, 0.012, Part::Arm);
            link(k3, b3, 0.012, Part::Arm);
            joints.push((k3, 0.02));
            let b_rest = add2(k, scale2(rot2(unit2(sub2(a0, k)), s * FRAC_PI_2), rb));
            let top = match lie {
                Lie::Across => {
                    let along = rot2(unit2(sub2(b_rest, k)), s * FRAC_PI_2);
                    let along = if along.1 > 0.0 { scale2(along, -1.0) } else { along };
                    let foot = add2(b_rest, scale2(along, 0.20));
                    Vec3::new(ax - 0.04, foot.0, foot.1)
                }
                Lie::Forward => Vec3::new(ax + ROCKER_DAMPER_LENGTH, b_rest.0, b_rest.1),
            };
            link(b3, top, 0.006, Part::Rod);
            link(b3 + (top - b3) * 0.45, top, 0.02, Part::Damper);
            (b3, top)
        };
        let spring = if front {
            let spring = rocker(self.body.suspension.front_rocker, Lie::Across, &mut link, &mut joints);

            if tie_rod.is_none() {
                let z = 0.19;
                let arm_end = self.kingpin_at(corner, w.travel, z) + Quat::from_axis_angle(Vec3::Z, w.steer).rotate(Vec3::new(0.11, -s * 0.02, 0.0));
                let shift = 0.11 * 0.5 * (wheels[0].steer.psin() + wheels[1].steer.psin());
                link(self.kingpin_at(corner, w.travel, z), arm_end, 0.012, Part::Upright);
                link(arm_end, Vec3::new(ax + 0.11, s * 0.20 + shift, z), 0.009, Part::Rod);
            }
            spring
        } else {
            let spring = match self.body.suspension.rear() {
                RearSpring::Rocker(k) => rocker(k, Lie::Forward, &mut link, &mut joints),
                RearSpring::Top((ty, tz)) => {
                    let top = Vec3::new(ax, s * ty, tz);
                    link(mount, top, 0.007, Part::Rod);
                    link(mount + (top - mount) * 0.45, top, 0.022, Part::Damper);
                    link(top, Vec3::new(ax, s * 0.12, tz), 0.016, Part::Frame);
                    joints.push((top, 0.02));
                    (mount, top)
                }
            };
            let inboard = Vec3::new(ax, s * 0.11, self.radius[a]);
            link(inboard, centre, 0.016, Part::Shaft);
            joints.push((inboard, 0.035));
            joints.push((centre - out * 0.075, 0.035));
            if tie_rod.is_none() {
                link(lbj + Vec3::new(-0.10, 0.0, 0.04), lower_in + Vec3::new(-0.20, 0.0, 0.04), 0.009, Part::Arm);
            }
            spring
        };
        if let Some((inner, outer)) = tie_rod {
            links.push(Link { a: self.kingpin_at(corner, w.travel, outer.z), b: outer, radius: 0.012, part: Part::Upright });
            links.push(Link { a: outer, b: inner, radius: 0.009, part: Part::Rod });
            joints.push((outer, 0.016));
            joints.push((inner, 0.016));
        }
        CornerParts { links, joints, spring }
    }

    fn spring_length(&self, axle: usize) -> f64 {
        let (a, b) = self.corner_parts(2 * axle, &[WheelState::default(); 4]).spring;
        SPRING_SPAN * (b - a).length()
    }
}

const SPRING_SPAN: f64 = 0.6;
const ROCKER_DAMPER_LENGTH: f64 = 0.20;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Lie {
    Across,
    Forward,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Part {
    Arm,
    Frame,
    Upright,
    Rod,
    Damper,
    Shaft,
    Disc,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Link {
    pub a: Vec3,
    pub b: Vec3,
    pub radius: f64,
    pub part: Part,
}

pub const CORNER_LINKS: usize = 19;
pub const CORNER_JOINTS: usize = 11;

#[derive(Debug, Clone, Copy)]
pub struct CornerParts {
    pub links: Fixed<Link, CORNER_LINKS>,
    pub joints: Fixed<(Vec3, f64), CORNER_JOINTS>,
    pub spring: (Vec3, Vec3),
}

#[derive(Debug, Clone, Copy)]
pub struct Fixed<T: Copy, const N: usize> {
    items: [T; N],
    len: usize,
}

impl<T: Copy, const N: usize> Fixed<T, N> {
    fn new(fill: T) -> Self {
        Self { items: [fill; N], len: 0 }
    }

    fn push(&mut self, item: T) {
        self.items[self.len] = item;
        self.len += 1;
    }
}

impl<T: Copy, const N: usize> std::ops::Deref for Fixed<T, N> {
    type Target = [T];
    fn deref(&self) -> &[T] {
        &self.items[..self.len]
    }
}

impl<'a, T: Copy, const N: usize> IntoIterator for &'a Fixed<T, N> {
    type Item = &'a T;
    type IntoIter = std::slice::Iter<'a, T>;
    fn into_iter(self) -> Self::IntoIter {
        self.iter()
    }
}

type V2 = (f64, f64);
fn add2(a: V2, b: V2) -> V2 {
    (a.0 + b.0, a.1 + b.1)
}
fn sub2(a: V2, b: V2) -> V2 {
    (a.0 - b.0, a.1 - b.1)
}
fn scale2(a: V2, k: f64) -> V2 {
    (a.0 * k, a.1 * k)
}
fn len2(a: V2) -> f64 {
    a.0.phypot(a.1)
}
fn unit2(a: V2) -> V2 {
    scale2(a, 1.0 / len2(a).max(1e-12))
}
fn rot2(a: V2, angle: f64) -> V2 {
    let (s, c) = angle.psin_cos();
    (a.0 * c - a.1 * s, a.0 * s + a.1 * c)
}
fn rack_for_steer(k: &CornerKinematics, travel: f64, steer: f64) -> f64 {
    let mut rack = 0.0;
    for _ in 0..4 {
        let p = k.pose_with_rack(travel, rack);
        if p.steer_per_rack.abs() < 1e-9 {
            return rack;
        }
        rack = (rack + (steer - p.steer) / p.steer_per_rack).clamp(-MAX_RACK_TRAVEL, MAX_RACK_TRAVEL);
    }
    rack
}

const MAX_RACK_TRAVEL: f64 = 0.08;

fn circles(c0: V2, r0: f64, c1: V2, r1: f64) -> Option<[V2; 2]> {
    let d = sub2(c1, c0);
    let dist = len2(d);
    if dist < 1e-12 {
        return None;
    }
    let a = (r0 * r0 - r1 * r1 + dist * dist) / (2.0 * dist);
    let h2 = r0 * r0 - a * a;
    if h2 < 0.0 {
        return None;
    }
    let u = scale2(d, 1.0 / dist);
    let mid = add2(c0, scale2(u, a));
    let n = scale2(rot2(u, FRAC_PI_2), h2.sqrt());
    Some([add2(mid, n), sub2(mid, n)])
}

#[derive(Debug, Clone, Copy)]
struct Section {
    x: f64,
    half_width: f64,
    bottom: f64,
    top: f64,
    exponent: f64,
}

const fn sec(x: f64, half_width: f64, bottom: f64, top: f64, exponent: f64) -> Section {
    Section { x, half_width, bottom, top, exponent }
}

#[derive(Debug, Clone, Copy)]
struct Segments {
    outline: usize,
    tire: usize,
    rim: usize,
    hub: usize,
    ball: usize,
    tube: usize,
    disc: usize,
    cylinder: usize,
    helmet: usize,
}

const DISC_RADIUS: f64 = 0.115;
const DISC_THICKNESS: f64 = 0.014;

fn disc_mesh(segments: usize) -> Mesh {
    tube(Vec3::ZERO, Vec3::new(0.0, 0.0, DISC_THICKNESS), DISC_RADIUS, segments)
}

const FULL: Segments = Segments {
    outline: 40,
    tire: 64,
    rim: 48,
    hub: 32,
    ball: 14,
    tube: 14,
    disc: 48,
    cylinder: 28,
    helmet: 32,
};

fn body_loft(sections: &[Section], y: f64, outline: usize) -> Mesh {
    let s: Vec<LoftSection> = sections
        .iter()
        .map(|s| {
            let mut points = superellipse(s.half_width, 0.5 * (s.top - s.bottom), s.exponent, outline);
            points.rotate_left(3 * outline / 4);
            LoftSection { center: Vec3::new(s.x, y, 0.5 * (s.bottom + s.top)), outline: points }
        })
        .collect();
    loft_uv(&s, true)
}

fn x_cylinder(x0: f64, x1: f64, r0: f64, r1: f64, y: f64, z: f64, segments: usize) -> Mesh {
    let len = (x1 - x0).abs();
    let dir = if x1 > x0 { Vec3::X } else { -Vec3::X };
    lathe(&[[0.0, 0.0], [r0, 0.0], [r1, len], [0.0, len]], segments, false).transformed(z_to(dir), Vec3::new(x0, y, z))
}

fn tube_path(points: &[Vec3], radius: f64, segments: usize) -> Mesh {
    let mut m = Mesh::new();
    for w in points.windows(2) {
        m.append(&tube(w[0], w[1], radius, segments));
    }
    for &p in &points[1..points.len() - 1] {
        m.append(&sphere(radius, segments).transformed(Quat::IDENTITY, p));
    }
    m
}

fn sections(rows: &[[f64; 5]]) -> Vec<Section> {
    rows.iter().map(|r| sec(r[0], r[1], r[2], r[3], r[4])).collect()
}

fn loft_sections(body: &Body, finish: Finish) -> Option<(Vec<Section>, f64)> {
    body.first_loft(finish).map(|l| (sections(&l.sections), l.y))
}

#[cfg(test)]
pub fn scuttle_x(body: &Body) -> f64 {
    loft_sections(body, Finish::Nose).map_or(f64::MAX, |(s, _)| s[0].x)
}

#[cfg(test)]
pub fn nose_top(body: &Body, x: f64) -> f64 {
    let (nose, _) = loft_sections(body, Finish::Nose).expect("a nose");
    let i = nose.windows(2).position(|w| x <= w[1].x).unwrap_or(nose.len() - 2);
    let (a, b) = (nose[i], nose[i + 1]);
    let t = ((x - a.x) / (b.x - a.x)).clamp(0.0, 1.0);
    a.top + (b.top - a.top) * t + 0.008
}

fn section_at(sections: &[Section], x: f64) -> Section {
    let i = sections.windows(2).position(|w| x <= w[1].x).unwrap_or(sections.len() - 2);
    let (a, b) = (sections[i], sections[i + 1]);
    let t = ((x - a.x) / (b.x - a.x)).clamp(0.0, 1.0);
    let mix = |p: f64, q: f64| p + (q - p) * t;
    sec(mix(a.x, b.x), mix(a.half_width, b.half_width), mix(a.bottom, b.bottom), mix(a.top, b.top), mix(a.exponent, b.exponent))
}

fn loft_top(sections: &[Section], x: f64, y: f64) -> f64 {
    let s = section_at(sections, x);
    let (a, b) = (s.half_width, 0.5 * (s.top - s.bottom));
    let t = (y.abs() / a).min(1.0);
    0.5 * (s.top + s.bottom) + b * (1.0 - t.ppowf(s.exponent)).max(0.0).ppowf(1.0 / s.exponent)
}

pub fn cowl_top(body: &Body, x: f64, y: f64) -> f64 {
    loft_sections(body, Finish::Cowl).map_or(0.0, |(cowl, _)| loft_top(&cowl, x, y))
}

#[cfg(test)]
fn loft_side(sections: &[Section], x: f64, z: f64) -> f64 {
    let s = section_at(sections, x);
    let (a, b) = (s.half_width, 0.5 * (s.top - s.bottom));
    let t = ((z - 0.5 * (s.top + s.bottom)).abs() / b).min(1.0);
    a * (1.0 - t.ppowf(s.exponent)).max(0.0).ppowf(1.0 / s.exponent)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum NumberPanel {
    Nose,
    Side(f64),
}

impl NumberPanel {
    pub const ALL: [NumberPanel; 3] = [Self::Nose, Self::Side(1.0), Self::Side(-1.0)];

    #[cfg(test)]
    fn surface(self, body: &Body, u: f64, v: f64) -> Vec3 {
        let places = &body.livery;
        match self {
            Self::Nose => {
                let (nose, _) = loft_sections(body, Finish::Nose).expect("a nose");
                let (x, y) = (places.nose_number_x - v, u);
                Vec3::new(x, y, loft_top(&nose, x, y))
            }
            Self::Side(side) => {
                let (pod, pod_y) = loft_sections(body, Finish::Sidepod).expect("a sidepod");
                let (x, z) = (places.side_number.0 - side * u, places.side_number.1 + v);
                Vec3::new(x, side * (pod_y + loft_side(&pod, x, z)), z)
            }
        }
    }

    #[cfg(test)]
    pub fn place(self, body: &Body, u: f64, v: f64, lift: f64) -> (Vec3, Vec3) {
        let e = 1e-3;
        let du = self.surface(body, u + e, v) - self.surface(body, u - e, v);
        let dv = self.surface(body, u, v + e) - self.surface(body, u, v - e);
        let n = du.cross(dv).try_normalize().unwrap_or(Vec3::Z);
        (self.surface(body, u, v) + n * lift, n)
    }

    pub fn on(self, panel: Panel) -> bool {
        matches!((self, panel), (Self::Nose, Panel::Nose) | (Self::Side(_), Panel::Sidepod))
    }

    pub fn project(self, places: &LiveryPlaces, p: [f64; 3], n: [f64; 3]) -> Option<[f64; 2]> {
        let (sx, sz) = places.side_number;
        match self {
            Self::Nose => (n[2] > 0.5).then(|| [p[1], places.nose_number_x - p[0]]),
            Self::Side(side) => (n[1] * side > 0.5).then(|| [-side * (p[0] - sx), p[2] - sz]),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Panel {
    Nose,
    Tub,
    EngineCover,
    Cowl,
    CockpitSide,
    Sidepod,
    Helmet,
    Suit,
    Plain,
    Tire(usize),
}

impl Panel {
    pub fn texel_scale(self) -> f64 {
        match self {
            Panel::Tire(_) => TIRE_TEXEL_SCALE,
            _ => 1.0,
        }
    }

    pub fn of(finish: Finish) -> Option<Panel> {
        match finish {
            Finish::Nose => Some(Panel::Nose),
            Finish::Tub => Some(Panel::Tub),
            Finish::EngineCover => Some(Panel::EngineCover),
            Finish::Cowl => Some(Panel::Cowl),
            Finish::CockpitSide => Some(Panel::CockpitSide),
            Finish::Sidepod => Some(Panel::Sidepod),
            Finish::Plain => Some(Panel::Plain),
            _ => None,
        }
    }
}

fn in_order(body: &Body) -> impl Iterator<Item = (&BodyPart, f64)> {
    let once = body.part.iter().filter(|p| !p.mirrored()).map(|p| (p, 1.0));
    let sides = [-1.0, 1.0].into_iter().flat_map(|side| body.part.iter().filter(|p| p.mirrored()).map(move |p| (p, side)));
    once.chain(sides)
}

fn finished(body: &Body, finish: Finish) -> impl Iterator<Item = (&BodyPart, f64)> {
    in_order(body).filter(move |(p, _)| p.finish() == finish)
}

const AEROFOIL_POINTS: usize = 32;

fn aerofoil(w: &Wing, points: usize) -> Vec<[f64; 2]> {
    let half = points / 2;
    let (s, c) = w.angle_deg.to_radians().psin_cos();
    let surface = |t: f64, upper: bool| {
        let thick = 5.0 * w.thickness * (0.2969 * t.sqrt() - 0.1260 * t - 0.3516 * t * t + 0.2843 * t * t * t - 0.1015 * t * t * t * t);
        let mean = -4.0 * w.camber * t * (1.0 - t);
        let along = t * w.chord;
        let up = (mean + if upper { thick } else { -thick }) * w.chord;
        [up * s - along * c, along * s + up * c]
    };
    let mut ring = Vec::with_capacity(2 * half + 1);
    for k in 0..half {
        let t = 0.5 * (1.0 - (PI * k as f64 / half as f64).pcos());
        ring.push(surface(1.0 - t, true));
    }
    for k in 0..=half {
        let t = 0.5 * (1.0 - (PI * k as f64 / half as f64).pcos());
        ring.push(surface(t, false));
    }
    ring
}

fn across(outline: &[[f64; 2]], x: f64, z: f64, ys: [f64; 2]) -> Mesh {
    let n = outline.len() as f64;
    let (cx, cz) = outline.iter().fold((0.0, 0.0), |(a, b), p| (a + p[0] / n, b + p[1] / n));
    let ring: Vec<[f64; 2]> = outline.iter().map(|p| [-(p[0] - cx), p[1] - cz]).collect();
    let at = |y: f64| LoftSection { center: Vec3::new(x + cx, y, z + cz), outline: ring.clone() };
    loft_uv(&[at(ys[0]), at(ys[1])], true)
}

fn wing_mesh(w: &Wing, side: f64) -> Mesh {
    let y = side * w.y;
    let ys = [y - 0.5 * w.span, y + 0.5 * w.span];
    let ring = aerofoil(w, AEROFOIL_POINTS);
    let ends = LoftSection { center: Vec3::new(w.x, 0.0, w.z), outline: ring.iter().map(|p| [-p[0], p[1]]).collect() };
    let mut m = loft_uv(&[LoftSection { center: Vec3::new(w.x, ys[0], w.z), ..ends.clone() }, LoftSection { center: Vec3::new(w.x, ys[1], w.z), ..ends }], false);
    let half = AEROFOIL_POINTS / 2;
    let mut rungs: Vec<[usize; 3]> = Vec::with_capacity(2 * half);
    for k in 0..half - 1 {
        let (a, b, c, d) = (k, k + 1, 2 * half - k - 1, 2 * half - k);
        rungs.extend([[a, b, c], [a, c, d]]);
    }
    rungs.push([half - 1, half, half + 1]);
    for (end, y) in ys.into_iter().enumerate() {
        let out = if end == 0 { -Vec3::Y } else { Vec3::Y };
        let u = if end == 0 { 0.0 } else { (ys[1] - ys[0]) as f32 };
        let base = m.vertices.len() as u32;
        for p in &ring {
            let q = Vec3::new(w.x + p[0], y, w.z + p[1]);
            m.vertices.push(MeshVertex { position: [q.x as f32, q.y as f32, q.z as f32], normal: [out.x as f32, out.y as f32, out.z as f32], color: [1.0; 3], uv: [u, 0.0] });
        }
        let at = |i: usize| Vec3::new(w.x + ring[i][0], y, w.z + ring[i][1]);
        for [a, b, c] in &rungs {
            let face = (at(*b) - at(*a)).cross(at(*c) - at(*a));
            let (b, c) = if face.dot(out) >= 0.0 { (b, c) } else { (c, b) };
            m.indices.extend([base + *a as u32, base + *b as u32, base + *c as u32]);
        }
    }
    m
}

fn plate_mesh(p: &Plate, side: f64) -> Mesh {
    let y = side * p.y;
    across(&p.outline, 0.0, 0.0, [y - 0.5 * p.thickness, y + 0.5 * p.thickness])
}

fn tubes_mesh(t: &Tubes, side: f64, seg: Segments) -> Mesh {
    let points: Vec<Vec3> = t.points.iter().map(|p| Vec3::new(p[0], side * p[1], p[2])).collect();
    if t.smooth {
        return swept_tube(&catmull_rom(&points, SMOOTH_STEPS), t.radius, t.segments.map_or(seg.cylinder, |s| seg.cylinder.min(s)));
    }
    tube_path(&points, t.radius, t.segments.map_or(seg.tube, |s| seg.tube.min(s)))
}

const SMOOTH_STEPS: usize = 12;

fn catmull_rom(points: &[Vec3], steps: usize) -> Vec<Vec3> {
    let n = points.len();
    if n < 3 {
        return points.to_vec();
    }
    let at = |i: isize| match i {
        -1 => points[0] * 2.0 - points[1],
        i if i as usize >= n => points[n - 1] * 2.0 - points[n - 2],
        i => points[i as usize],
    };
    let mut out = Vec::with_capacity((n - 1) * steps + 1);
    for i in 0..n - 1 {
        let k = i as isize;
        let (p0, p1, p2, p3) = (at(k - 1), at(k), at(k + 1), at(k + 2));
        for s in 0..steps {
            let t = s as f64 / steps as f64;
            let (t2, t3) = (t * t, t * t * t);
            out.push((p1 * 2.0 + (p2 - p0) * t + (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3) * t2 + (p1 * 3.0 - p0 - p2 * 3.0 + p3) * t3) * 0.5);
        }
    }
    out.push(points[n - 1]);
    out
}

fn swept_tube(path: &[Vec3], radius: f64, segments: usize) -> Mesh {
    let n = path.len();
    let tangent = |i: usize| (path[(i + 1).min(n - 1)] - path[i.saturating_sub(1)]).try_normalize().unwrap_or(Vec3::X);
    let t0 = tangent(0);
    let seed = if t0.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let mut normal = (seed - t0 * seed.dot(t0)).try_normalize().unwrap_or(Vec3::Z);
    let mut m = Mesh::new();
    let mut rings = Vec::with_capacity(n);
    for (i, &p) in path.iter().enumerate() {
        let t = tangent(i);
        normal = (normal - t * normal.dot(t)).try_normalize().unwrap_or(normal);
        let binormal = t.cross(normal);
        let dirs: Vec<Vec3> = (0..segments)
            .map(|j| {
                let (s, c) = (TAU * j as f64 / segments as f64).psin_cos();
                normal * c + binormal * s
            })
            .collect();
        let first = m.vertices.len() as u32;
        for &d in &dirs {
            push_vertex(&mut m, p + d * radius, d);
        }
        rings.push((first, t, dirs));
    }
    let s = segments as u32;
    for w in rings.windows(2) {
        let (a, b) = (w[0].0, w[1].0);
        for j in 0..s {
            let k = (j + 1) % s;
            m.indices.extend_from_slice(&[a + j, b + k, b + j, a + j, a + k, b + k]);
        }
    }
    for (end, flip) in [(0, true), (n - 1, false)] {
        let (_, t, dirs) = &rings[end];
        let out = if flip { -*t } else { *t };
        let centre = push_vertex(&mut m, path[end], out);
        let first = m.vertices.len() as u32;
        for &d in dirs {
            push_vertex(&mut m, path[end] + d * radius, out);
        }
        for j in 0..s {
            let k = (j + 1) % s;
            let tri = if flip { [centre, first + k, first + j] } else { [centre, first + j, first + k] };
            m.indices.extend_from_slice(&tri);
        }
    }
    m
}

fn push_vertex(m: &mut Mesh, p: Vec3, n: Vec3) -> u32 {
    m.vertices.push(MeshVertex { position: [p.x as f32, p.y as f32, p.z as f32], normal: [n.x as f32, n.y as f32, n.z as f32], color: [1.0; 3], uv: [0.0; 2] });
    (m.vertices.len() - 1) as u32
}

fn part_mesh(part: &BodyPart, side: f64, seg: Segments) -> Mesh {
    match part {
        BodyPart::Loft(l) => body_loft(&sections(&l.sections), side * l.y, seg.outline),
        BodyPart::Wing(w) => wing_mesh(w, side),
        BodyPart::Plate(p) => plate_mesh(p, side),
        BodyPart::Tubes(t) => tubes_mesh(t, side, seg),
    }
}

fn bare(body: &Body, finish: Finish, seg: Segments, mut into: Mesh) -> Mesh {
    for (part, side) in finished(body, finish) {
        into.append(&part_mesh(part, side, seg));
    }
    into
}

fn moved(rows: &[Section], at: Vec3) -> Vec<Section> {
    rows.iter().map(|s| sec(s.x + at.x, s.half_width, s.bottom + at.z, s.top + at.z, s.exponent)).collect()
}

const TIRE_TEXEL_SCALE: f64 = 1.5;
pub const SKIN_SIZE: usize = 2048;
const SKIN_DENSITY: f64 = 512.0;
const PLAIN_PATCH: f64 = 0.02;

const DRIVER: [Section; 4] = [
    sec(-0.56, 0.17, 0.36, 0.66, 2.6),
    sec(-0.48, 0.21, 0.36, 0.72, 3.0),
    sec(-0.38, 0.20, 0.36, 0.70, 3.0),
    sec(-0.28, 0.16, 0.36, 0.60, 2.6),
];

pub struct Parts {
    pub paint: Mesh,
    pub dark: Mesh,
    pub frame: Mesh,
    pub casting: Mesh,
    pub exhaust: Mesh,
    pub kit: Mesh,
    pub visor: Mesh,
    pub suit: Mesh,
    pub lamp: Mesh,
    pub glass: Mesh,
    pub seat: Mesh,
    pub trim: Mesh,
    pub helmet: Mesh,
    pub hans: Mesh,
    pub tires: [Mesh; 2],
    pub rims: [Mesh; 2],
    pub spokes: [Mesh; 2],
    pub spoke_discs: [Mesh; 2],
    pub mirrors: [Mesh; 2],
    pub tube: Mesh,
    pub ball: Mesh,
    pub springs: [Mesh; 2],
}

impl Parts {
    #[cfg(test)]
    pub fn all(&self) -> Vec<(&'static str, &Mesh)> {
        vec![
            ("paint", &self.paint),
            ("dark", &self.dark),
            ("frame", &self.frame),
            ("casting", &self.casting),
            ("exhaust", &self.exhaust),
            ("kit", &self.kit),
            ("visor", &self.visor),
            ("suit", &self.suit),
            ("lamp", &self.lamp),
            ("glass", &self.glass),
            ("seat", &self.seat),
            ("helmet", &self.helmet),
            ("hans", &self.hans),
            ("front tire", &self.tires[0]),
            ("rear tire", &self.tires[1]),
            ("front rim", &self.rims[0]),
            ("rear rim", &self.rims[1]),
            ("front spokes", &self.spokes[0]),
            ("rear spokes", &self.spokes[1]),
            ("tube", &self.tube),
            ("ball", &self.ball),
            ("front spring", &self.springs[0]),
            ("rear spring", &self.springs[1]),
        ]
    }

    pub fn body(&self) -> [&Mesh; 9] {
        [&self.paint, &self.dark, &self.frame, &self.casting, &self.exhaust, &self.kit, &self.lamp, &self.glass, &self.seat]
    }

    pub fn driver(&self) -> [&Mesh; 5] {
        [&self.helmet, &self.visor, &self.suit, &self.trim, &self.hans]
    }

    #[cfg(test)]
    pub fn drawn(&self) -> Vec<&Mesh> {
        self.body().into_iter().chain(self.driver()).collect()
    }
}

const BODY_MATERIALS: [Material; 9] = [PAINT, DARK, FRAME, CASTING, EXHAUST, KIT, LAMP, GLASS, SEAT];
const DRIVER_MATERIALS: [Material; 5] = [PAINT, VISOR, SUIT, KIT, KIT];

const CHIN_BAR: f64 = 0.022;
const VISOR_OPENING: [f64; 3] = [0.86, 0.13, 0.25];
const VISOR_SEAL_RADIUS: f64 = 0.003;
const PEAK_RADIUS: f64 = 0.0055;
const PEAK_LIFT: f64 = 0.06;

fn smoothstep(e0: f64, e1: f64, x: f64) -> f64 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

pub fn in_visor_opening(n: [f64; 3]) -> bool {
    let [a, z0, b] = VISOR_OPENING;
    n[0] > 0.0 && (n[1] / a).powi(4) + ((n[2] - z0) / b).powi(4) < 1.0
}

fn helmet_shell(seg: Segments, at: Vec3) -> Mesh {
    let (hc, hr) = HELMET;
    let hc = hc + at;
    let rings = (seg.helmet / 2).max(2);
    let profile: Vec<[f64; 2]> = (0..=rings)
        .map(|i| {
            let a = -FRAC_PI_2 + PI * i as f64 / rings as f64;
            [if i == 0 || i == rings { 0.0 } else { hr * a.pcos() }, hr * a.psin()]
        })
        .collect();
    let mut m = lathe_uv(&profile, seg.helmet, false).transformed(Quat::from_axis_angle(Vec3::Z, PI), Vec3::ZERO);
    for v in &mut m.vertices {
        let n = v.normal.map(f64::from);
        let chin = CHIN_BAR * smoothstep(0.25, 0.8, n[0]) * smoothstep(-0.2, -0.55, n[2]);
        v.position[0] += chin as f32;
        v.uv[0] *= (TAU * hr) as f32;
    }
    m.transformed(Quat::IDENTITY, hc)
}

fn visor_edge(from: f64, to: f64, lift: f64, out: f64, at: Vec3) -> Vec<Vec3> {
    let (hc, hr) = HELMET;
    let hc = hc + at;
    let [a, z0, b] = VISOR_OPENING;
    (0..=48)
        .map(|k| {
            let t = from + (to - from) * f64::from(k) / 48.0;
            let (s, c) = t.psin_cos();
            let (ny, nz) = (a * c.signum() * c.abs().sqrt(), z0 + lift + b * s.signum() * s.abs().sqrt());
            let nx = (1.0 - ny * ny - nz * nz).max(0.04).sqrt();
            hc + Vec3::new(nx, ny, nz).try_normalize().unwrap_or(Vec3::X) * (hr + out)
        })
        .collect()
}

fn driver_kit(seg: Segments, at: Vec3) -> Mesh {
    let mut kit = Mesh::new();
    for y in [-1.0, 1.0] {
        let yoke = [Vec3::new(-0.37, y * 0.095, 0.712), Vec3::new(-0.45, y * 0.115, 0.735), Vec3::new(-0.515, y * 0.075, 0.748), Vec3::new(-0.535, 0.0, 0.752)];
        kit.append(&tube_path(&yoke.map(|p| p + at), 0.016, seg.tube));
    }
    kit.append(&cuboid(Vec3::new(0.016, 0.10, 0.04)).transformed(Quat::from_axis_angle(Vec3::Y, 0.3), Vec3::new(-0.54, 0.0, 0.765) + at));
    kit
}

fn helmet_trim(seg: Segments, at: Vec3) -> Mesh {
    let mut trim = tube_path(&visor_edge(0.0, TAU, 0.0, 0.001, at), VISOR_SEAL_RADIUS, seg.tube.min(8));
    trim.append(&tube_path(&visor_edge(0.2 * PI, 0.8 * PI, PEAK_LIFT, PEAK_RADIUS, at), PEAK_RADIUS, seg.tube.min(8)));
    turned_from(&trim, crate::cockpit::EYE + at, crate::head::MAX_OFFSET)
}

fn turned_from(mesh: &Mesh, eye: Vec3, reach: f64) -> Mesh {
    let at = |i: u32| {
        let p = mesh.vertices[i as usize].position;
        Vec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]))
    };
    let mut out = Mesh { vertices: mesh.vertices.clone(), indices: Vec::new() };
    for t in mesh.indices.as_chunks::<3>().0 {
        let [a, b, c] = t.map(at);
        let n = (b - a).cross(c - a);
        let reach_along = reach * (n.x.abs() + n.y.abs() + n.z.abs());
        if n.dot(eye - a) + reach_along < 0.0 {
            out.indices.extend_from_slice(t);
        }
    }
    out
}

const VISOR_CENTRE: Vec3 = Vec3::new(-0.392, 0.0, 0.862);
const VISOR_HALF: Vec3 = Vec3::new(0.128, 0.110, 0.05);

fn tire_shape(tire: &TireShape, seg: Segments) -> Mesh {
    lathe_uv(&tire.profile(), seg.tire, true).transformed(Quat::from_axis_angle(Vec3::X, -FRAC_PI_2), Vec3::ZERO)
}

fn rim_size(tire: &TireShape) -> (f64, f64) {
    let rb = tire.rim_radius - 0.002;
    let hw = 0.5 * 0.84 * tire.width - 0.002;
    (rb, hw - 0.03)
}

fn rim(tire: &TireShape, seg: Segments) -> Mesh {
    let (rb, face) = rim_size(tire);
    let hw = face + 0.03;
    let to_y = Quat::from_axis_angle(Vec3::X, -FRAC_PI_2);
    let mut m = lathe(&[[rb - 0.012, -hw], [rb, -hw], [rb, hw], [rb - 0.012, hw]], seg.rim, true).transformed(to_y, Vec3::ZERO);
    m.append(&lathe(&hub_profile(face, seg.hub), seg.hub, false).transformed(to_y, Vec3::ZERO));
    m
}

fn hub_profile(face: f64, segments: usize) -> Vec<[f64; 2]> {
    const R: f64 = 0.055;
    const BOSS: f64 = 0.006;
    const DOME: f64 = 0.022;
    let steps = (segments / 6).clamp(1, 5);
    let mut p = vec![[0.0, face - 0.03], [R, face - 0.03], [R, face + BOSS]];
    for k in 1..=steps {
        let t = FRAC_PI_2 * k as f64 / steps as f64;
        let r = if k == steps { 0.0 } else { R * t.pcos() };
        p.push([r, face + BOSS + DOME * t.psin()]);
    }
    p
}

fn spokes(tire: &TireShape, rims: &Rims) -> Mesh {
    let (rb, face) = rim_size(tire);
    let (r0, r1) = (rims.spoke_from, rb - 0.008);
    let mut m = Mesh::new();
    for k in 0..rims.spokes {
        let turn = Quat::from_axis_angle(Vec3::Y, TAU * f64::from(k) / f64::from(rims.spokes));
        let spoke = cuboid(Vec3::new(2.0 * rims.spoke_half_width, 0.018, r1 - r0));
        m.append(&spoke.transformed(turn, turn.rotate(Vec3::new(0.0, face, 0.5 * (r0 + r1)))));
    }
    m
}

fn spoke_disc(tire: &TireShape, rims: &Rims) -> Mesh {
    const SEGMENTS: u32 = 48;
    let (rb, face) = rim_size(tire);
    let (r0, r1, y) = (rims.spoke_from, rb - 0.008, face + 0.0095);
    let mut m = Mesh::new();
    for k in 0..SEGMENTS {
        let a = TAU * f64::from(k) / f64::from(SEGMENTS);
        for r in [r0, r1] {
            let (x, z) = (r * a.psin(), r * a.pcos());
            m.vertices.push(MeshVertex { position: [x as f32, y as f32, z as f32], normal: [0.0, 1.0, 0.0], color: [1.0; 3], uv: [x as f32, z as f32] });
        }
        let (i, j) = (2 * k, 2 * ((k + 1) % SEGMENTS));
        m.indices.extend([i, i + 1, j + 1, i, j + 1, j]);
    }
    m
}

pub fn spokes_blurred(omega: f64, shutter: f64) -> bool {
    (omega * shutter).abs() > BLUR_FROM
}

pub fn mirror_frame(body: &Body, side: f64) -> (Vec3, Vec3, Vec3) {
    let (f, a) = (body.mirrors.face(), body.mirrors.aim());
    let face = Vec3::new(f.x, side * f.y, f.z);
    let aim = Vec3::new(a.x, side * a.y, a.z).try_normalize().unwrap_or(-Vec3::X);
    let to_eye = (body.eye() - face).try_normalize().unwrap_or(-Vec3::X);
    let n = (to_eye + aim).try_normalize().unwrap_or(-Vec3::X);
    let right = Vec3::Z.cross(n).try_normalize().unwrap_or(Vec3::Y);
    (face, right, n.cross(right))
}

fn mirror_rotation(body: &Body, side: f64) -> Quat {
    let (_, right, up) = mirror_frame(body, side);
    let n = right.cross(up);
    Quat::from_mat3(&Mat3::from_rows(-n, n.cross(up), up).transpose())
}

fn mirror_face(body: &Body, side: f64) -> Mesh {
    let (face, right, up) = mirror_frame(body, side);
    let n = right.cross(up);
    let (hw, hh) = body.mirrors.half;
    let mut m = Mesh::new();
    for (u, v) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)] {
        let p = face + n * 0.0005 + right * ((2.0 * u - 1.0) * hw) + up * ((2.0 * v - 1.0) * hh);
        m.vertices.push(MeshVertex {
            position: [p.x as f32, p.y as f32, p.z as f32],
            normal: [n.x as f32, n.y as f32, n.z as f32],
            color: [1.0; 3],
            uv: [u as f32, v as f32],
        });
    }
    m.indices.extend([0, 1, 2, 0, 2, 3]);
    m
}

fn spring(length: f64) -> Mesh {
    const TURNS: f64 = 6.0;
    const PER_TURN: usize = 14;
    let (coil, wire) = (0.036, 0.0055);
    let n = (TURNS * PER_TURN as f64) as usize;
    let sections: Vec<LoftSection> = (0..=n)
        .map(|i| {
            let t = i as f64 / n as f64;
            let a = TAU * TURNS * t;
            LoftSection {
                center: Vec3::new(coil * a.pcos(), coil * a.psin(), wire + (length - 2.0 * wire) * t),
                outline: superellipse(wire, wire, 2.0, 8),
            }
        })
        .collect();
    loft(&sections, true)
}

pub fn parts(model: &CarModel) -> Parts {
    parts_at(model, FULL)
}

fn panel_meshes(model: &CarModel, seg: Segments) -> Vec<(Panel, Mesh)> {
    let o = seg.outline;
    let body = &model.body;
    let at = body.driver.at();
    let mut panels: Vec<(Panel, Mesh)> = in_order(body)
        .filter_map(|(part, side)| Panel::of(part.finish()).filter(|p| *p != Panel::Plain).map(|panel| (panel, part_mesh(part, side, seg))))
        .collect();
    let mut plain = Mesh::new();
    for y in [-1.0, 1.0] {
        let (face, ..) = mirror_frame(body, y);
        let turn = mirror_rotation(body, y);
        let stalk = body.mirrors.stalk_from();
        plain.append(&tube(Vec3::new(stalk.x, y * stalk.y, stalk.z), face + turn.rotate(Vec3::new(0.03, -0.02 * y, 0.0)), 0.008, seg.tube.min(10)));
        let pod = [sec(0.003, 0.045, -0.026, 0.026, 3.5), sec(0.038, 0.05, -0.03, 0.03, 3.5), sec(0.063, 0.03, -0.018, 0.018, 3.0)];
        plain.append(&body_loft(&pod, 0.0, o).transformed(turn, face));
    }
    let mut plain = bare(body, Finish::Plain, seg, plain);
    for v in &mut plain.vertices {
        v.uv = [(0.5 * PLAIN_PATCH) as f32; 2];
    }
    plain.vertices.push(MeshVertex { uv: [0.0; 2], ..plain.vertices[0] });
    plain.vertices.push(MeshVertex { uv: [PLAIN_PATCH as f32; 2], ..plain.vertices[0] });
    panels.push((Panel::Helmet, helmet_shell(seg, at)));
    panels.push((Panel::Suit, body_loft(&moved(&DRIVER, at), at.y, o)));
    panels.push((Panel::Plain, plain));
    for (axle, tire) in model.tires.iter().enumerate() {
        let mut m = tire_shape(tire, seg);
        let round = TAU * tire.outer_radius;
        for v in &mut m.vertices {
            v.uv = [(f64::from(v.uv[0]) * round * TIRE_TEXEL_SCALE) as f32, (f64::from(v.uv[1]) * TIRE_TEXEL_SCALE) as f32];
        }
        panels.push((Panel::Tire(axle), m));
    }
    panels
}

pub fn skin_layout(model: &CarModel) -> Layout {
    let extents: Vec<_> = panel_meshes(model, FULL).iter().map(|(_, m)| skin::uv_extent(m)).collect();
    Layout::pack(&extents, SKIN_SIZE, SKIN_DENSITY)
}

pub fn skin_textures(model: &CarModel, numbers: &[u32]) -> MeshTextures {
    let layout = skin_layout(model);
    let panels = panel_meshes(model, FULL);
    let mapped: Vec<Mesh> = panels.iter().enumerate().map(|(k, (_, m))| layout.map(k, m)).collect();
    let parts: Vec<(usize, &Mesh)> = mapped.iter().enumerate().collect();
    let bake = skin::bake(&layout, &parts);
    let kinds: Vec<Panel> = panels.iter().map(|p| p.0).collect();
    crate::livery::car_textures(&model.body, &layout, &kinds, &bake, &model.tires, numbers)
}

struct Painted {
    paint: Mesh,
    tires: [Mesh; 2],
    suit: Mesh,
    helmet: Mesh,
}

fn painted(model: &CarModel, seg: Segments) -> Painted {
    let layout = skin_layout(model);
    let mut paint = Mesh::new();
    let mut tires = [Mesh::new(), Mesh::new()];
    let mut suit = Mesh::new();
    let mut helmet = Mesh::new();
    for (k, (panel, m)) in panel_meshes(model, seg).iter().enumerate() {
        let m = layout.map(k, m);
        match panel {
            Panel::Tire(axle) => tires[*axle] = m,
            Panel::Suit => suit = m,
            Panel::Helmet => helmet = m,
            Panel::Plain => {
                let mut m = m;
                m.vertices.truncate(m.vertices.len() - 2);
                paint.append(&m);
            }
            _ => paint.append(&m),
        }
    }
    Painted { paint, tires, suit, helmet }
}

fn parts_at(model: &CarModel, seg: Segments) -> Parts {
    let body = &model.body;
    let at = body.driver.at();
    let Painted { paint, tires: textured_tires, suit, helmet } = painted(model, seg);
    let dark = bare(body, Finish::Dark, seg, Mesh::new());

    let mut seat = crate::cockpit::box_uv(cuboid(Vec3::new(0.40, 0.44, 0.04))).transformed(Quat::IDENTITY, Vec3::new(-0.33, 0.0, 0.345) + at);
    seat.append(&crate::cockpit::box_uv(cuboid(Vec3::new(0.04, 0.44, 0.30))).transformed(Quat::from_axis_angle(Vec3::Y, -0.25), Vec3::new(-0.50, 0.0, 0.50) + at));

    let frame = bare(body, Finish::Frame, seg, Mesh::new());

    let rear_x = model.axle_x[1];
    let zg = model.radius[1] - 0.02;
    let mut casting = x_cylinder(rear_x + 0.18, rear_x, 0.16, 0.115, 0.0, zg, seg.cylinder);
    casting.append(&x_cylinder(rear_x, rear_x - 0.47, 0.115, 0.10, 0.0, zg, seg.cylinder));
    casting.append(&cuboid(Vec3::new(0.25, 0.12, 0.08)).transformed(Quat::IDENTITY, Vec3::new(rear_x - 0.27, 0.0, zg + 0.11)));
    casting.append(&tube(Vec3::new(rear_x - 0.44, 0.0, zg + 0.07), Vec3::new(rear_x - 0.51, 0.0, zg + 0.16), 0.008, seg.tube.min(8)));
    let casting = bare(body, Finish::Casting, seg, casting);
    let lamp = cuboid(Vec3::new(0.03, 0.08, 0.05)).transformed(Quat::IDENTITY, Vec3::new(rear_x - 0.525, 0.0, zg + 0.17));

    let path = body.exhaust.path(rear_x);
    let mut exhaust = tube_path(&path, body.exhaust.radius, seg.tube);
    exhaust.append(&tube(path[path.len() - 1], body.exhaust.tip(rear_x), body.exhaust.tip_radius, seg.cylinder.min(16)));
    let exhaust = bare(body, Finish::Exhaust, seg, exhaust);

    let kit = bare(body, Finish::Kit, seg, Mesh::new());
    let hans = driver_kit(seg, at);
    let trim = helmet_trim(seg, at);
    let visor = sphere(1.0, seg.helmet).scaled(VISOR_HALF).transformed(Quat::IDENTITY, VISOR_CENTRE + at);
    let mut glass = Mesh::new();
    for y in [-1.0, 1.0] {
        let (face, ..) = mirror_frame(body, y);
        let turn = mirror_rotation(body, y);
        glass.append(&cuboid(Vec3::new(0.004, 0.084, 0.044)).transformed(turn, face + turn.rotate(Vec3::new(0.002, 0.0, 0.0))));
    }

    Parts {
        paint,
        dark,
        frame,
        casting,
        exhaust,
        kit,
        visor,
        suit,
        lamp,
        glass,
        seat,
        trim,
        helmet,
        hans,
        tires: textured_tires,
        rims: [rim(&model.tires[0], seg), rim(&model.tires[1], seg)],
        spokes: [spokes(&model.tires[0], &body.rims), spokes(&model.tires[1], &body.rims)],
        spoke_discs: [spoke_disc(&model.tires[0], &body.rims), spoke_disc(&model.tires[1], &body.rims)],
        mirrors: [mirror_face(body, 1.0), mirror_face(body, -1.0)],
        tube: tube(Vec3::ZERO, Vec3::Z, 1.0, seg.tube),
        ball: sphere(1.0, seg.ball),
        springs: [spring(model.spring_length(0)), spring(model.spring_length(1))],
    }
}

const BRAKE_DUST: [f32; 3] = [0.09, 0.075, 0.06];
const DUST_COVER: f32 = 0.75;
const DUST_ROUGHNESS: f32 = 0.8;

fn dusty(m: Material, dust: f32) -> Material {
    let k = DUST_COVER * dust.clamp(0.0, 1.0);
    let base_color = std::array::from_fn(|i| m.base_color[i] + (BRAKE_DUST[i] - m.base_color[i]) * k);
    Material { base_color, roughness: m.roughness + (DUST_ROUGHNESS - m.roughness) * k, ..m }
}

const MIRROR_GLASS: Material = Material::metal([0.9; 3], 0.08);

const MODEL_FIT: f64 = 0.03;

#[cfg(windows)]
fn load_visual(path: Option<&std::path::Path>) -> Result<Option<VisualModel>, String> {
    match path {
        None => Ok(None),
        Some(p) if !p.exists() => {
            eprintln!("car model: {} not found: drawing the procedural car", p.display());
            Ok(None)
        }
        Some(p) => VisualModel::load(p).map(Some),
    }
}

pub fn fit_warnings(body: &Body, v: &VisualModel) -> Vec<String> {
    let mut out = Vec::new();
    if !v.driver
        && let Some((pivot, _)) = &v.steering_wheel
    {
        let held = crate::cockpit::WHEEL_CENTRE + body.driver.at() + body.cockpit.wheel_shift();
        let off = (pivot.translation - held).length();
        if off > MODEL_FIT {
            out.push(format!("the steering_wheel is {:.0} mm from where the driver's hands hold it ({:.3}, {:.3}, {:.3}): a wheel off the car's centreline", off * 1e3, held.x, held.y, held.z));
        }
    }
    out
}

pub struct CarMeshes {
    model: CarModel,
    ids: Ids,
    look: ModelParts<MeshId>,
    gloves: [[Shaded<MeshId>; 2]; 2],
    rig: Option<DriverRig>,
    numbers: Vec<u32>,
    cockpit_layers: TextureLayers,
    eye: Vec3,
    spring_length: [f64; 2],
    rain_light: bool,
}

struct DriverRig {
    rig: Rig,
    pieces: Shaded<MeshId>,
    meshes: Vec<MeshId>,
    work: RigWork,
}

struct Ids {
    body: Vec<(MeshId, Material)>,
    driver: Vec<(MeshId, Material)>,
    lens: MeshId,
    segment: MeshId,
    upper_arm: MeshId,
    tires: [MeshId; 2],
    rims: [MeshId; 2],
    spokes: [MeshId; 2],
    spoke_discs: [MeshId; 2],
    mirrors: [MeshId; 2],
    tube: MeshId,
    disc: MeshId,
    ball: MeshId,
    springs: [MeshId; 2],
}

type Shaded<T> = Vec<(T, Shading)>;

struct ModelParts<T> {
    body: Option<Shaded<T>>,
    wheels: Option<[Shaded<T>; 2]>,
    steering_wheel: Option<(Transform, Shaded<T>)>,
    glass: Shaded<T>,
    mirrors: Option<[(MirrorFace, T); 2]>,
    driver: bool,
    suspension: bool,
    display: WheelDisplay,
}

impl<T> ModelParts<T> {
    fn procedural() -> Self {
        ModelParts { body: None, wheels: None, steering_wheel: None, glass: Vec::new(), mirrors: None, driver: false, suspension: false, display: WheelDisplay::default() }
    }

    fn cockpit(&self) -> CockpitDraw {
        CockpitDraw { harness: !self.driver, wheel: self.steering_wheel.is_none() }
    }
}

impl<T: Copy> ModelParts<T> {
    fn map<U>(&self, f: &impl Fn(T) -> U) -> ModelParts<U> {
        let list = |l: &Vec<(T, Shading)>| l.iter().map(|&(t, s)| (f(t), s)).collect::<Vec<_>>();
        ModelParts {
            body: self.body.as_ref().map(list),
            wheels: self.wheels.as_ref().map(|w| w.each_ref().map(list)),
            steering_wheel: self.steering_wheel.as_ref().map(|(pivot, l)| (*pivot, list(l))),
            glass: list(&self.glass),
            mirrors: self.mirrors.map(|m| m.map(|(face, t)| (face, f(t)))),
            driver: self.driver,
            suspension: self.suspension,
            display: self.display.clone(),
        }
    }
}

#[cfg(windows)]
pub struct PreparedCar {
    model: CarModel,
    packed: PackedMeshes,
    textures: UploadedMeshTextures,
    numbers: Vec<u32>,
    look: ModelParts<usize>,
    cockpit_layers: TextureLayers,
    eye: Vec3,
    gloves: [[Shaded<usize>; 2]; 2],
    rig: Option<(Rig, Vec<(PackedSkin, Shading)>)>,
}

impl CarMeshes {
    #[cfg(windows)]
    pub fn new(renderer: &mut Renderer, model: CarModel, numbers: u32) -> Result<Self, Box<dyn std::error::Error + Send + Sync>> {
        let prepared = Self::prepare(&renderer.packer(), model, numbers)?;
        Ok(Self::upload(renderer, prepared))
    }

    #[cfg(windows)]
    pub fn prepare(packer: &MeshPacker, mut model: CarModel, numbers: u32) -> Result<PreparedCar, Box<dyn std::error::Error + Send + Sync>> {
        let visual = load_visual(model.visual.as_deref())?;
        if let Some(v) = visual.as_ref().filter(|v| !v.driver) {
            let grip = v.display.grip.map(|m| GripFit { circle: m.frame.translation.y.phypot(m.frame.translation.z), depth: m.frame.translation.x, tube: m.scale });
            model.body = Arc::new(model.body.seated(v.eye, v.steering_wheel.as_ref().map(|s| s.0), grip));
        }
        let gloves = crate::arms::gloves(model.body.cockpit.grip())?;
        if let (Some(v), Some(path)) = (&visual, &model.visual) {
            println!("car model: {} ({} triangles)", path.display(), v.triangles());
            for w in v.warnings.iter().chain(&fit_warnings(&model.body, v)) {
                eprintln!("car model: {w}");
            }
        }
        let p = parts(&model);
        let upper_arm = crate::arms::upper_arm(crate::arms::FULL);
        let mut meshes: Vec<&Mesh> = p.body().to_vec();
        meshes.extend(p.driver());
        meshes.push(&upper_arm);
        for pair in [&p.tires, &p.rims, &p.spokes, &p.spoke_discs, &p.mirrors] {
            meshes.extend(pair);
        }
        let disc = disc_mesh(FULL.disc);
        let (lens, segment) = (crate::cockpit::lens(), cuboid(Vec3::new(1.0, 1.0, 1.0)));
        meshes.extend([&p.tube, &disc, &p.ball, &p.springs[0], &p.springs[1], &lens, &segment]);
        let quads = visual.as_ref().and_then(|v| v.mirrors).map(|m| m.map(|f| f.quad()));
        let mut look = ModelParts::procedural();
        if let Some(v) = &visual {
            look.driver = v.driver;
            look.suspension = v.suspension;
            look.display = v.display.clone();
            let mut next = meshes.len();
            let mut take = |pieces: &[Piece]| {
                let l: Vec<(usize, Shading)> = pieces.iter().enumerate().map(|(k, p)| (next + k, p.shading)).collect();
                next += pieces.len();
                l
            };
            look.body = v.body.as_ref().map(|l| take(l));
            look.wheels = v.wheels.as_ref().map(|w| w.each_ref().map(|l| take(l)));
            look.steering_wheel = v.steering_wheel.as_ref().map(|(pivot, l)| (*pivot, take(l)));
            look.glass = take(&v.mirror_glass);
            if let Some(faces) = v.mirrors {
                look.mirrors = Some([(faces[0], next), (faces[1], next + 1)]);
            }
            let all = v.body.iter().chain(v.wheels.iter().flatten()).chain(v.steering_wheel.iter().map(|s| &s.1)).chain(std::iter::once(&v.mirror_glass));
            for pieces in all {
                meshes.extend(pieces.iter().map(|p| &p.mesh));
            }
            if let Some(q) = &quads {
                meshes.extend(q.iter());
            }
        }
        let mut glove_ids: [[Shaded<usize>; 2]; 2] = Default::default();
        for (ids, parts) in glove_ids.iter_mut().zip([&gloves.hands, &gloves.sleeves]) {
            for (side, pieces) in ids.iter_mut().zip(parts) {
                for p in pieces {
                    side.push((meshes.len(), p.shading));
                    meshes.push(&p.mesh);
                }
            }
        }
        let packed = packer.pack_meshes(&meshes)?;
        let numbers: Vec<u32> = (1..=numbers.max(1)).collect();
        let procedural_skin = visual.as_ref().is_none_or(|v| v.body.is_none() || v.wheels.is_none() || !v.driver);
        let mut textures = if procedural_skin { skin_textures(&model, &numbers) } else { MeshTextures { size: SKIN_SIZE, ..MeshTextures::default() } };
        let next_layers = |t: &MeshTextures| TextureLayers { color: Some(t.color.len() as u16), orm: Some(t.orm.len() as u16), normal: Some(t.normal.len() as u16), glow: None };
        let cockpit_layers = next_layers(&textures);
        let cockpit = crate::cockpit::print_textures();
        textures.color.extend(cockpit.color);
        textures.orm.extend(cockpit.orm);
        textures.normal.extend(cockpit.normal);
        let model_layers = next_layers(&textures);
        if let Some(v) = &visual {
            textures.color.extend(v.textures.color.iter().cloned());
            textures.orm.extend(v.textures.orm.iter().cloned());
            textures.normal.extend(v.textures.normal.iter().cloned());
        }
        let look = look.with_layers(model_layers);
        let glove_layers = next_layers(&textures);
        textures.color.extend(gloves.textures.color.iter().cloned());
        textures.orm.extend(gloves.textures.orm.iter().cloned());
        textures.normal.extend(gloves.textures.normal.iter().cloned());
        let glove_ids = glove_ids.map(|part| part.map(|l| l.into_iter().map(|(k, sh)| (k, sh.offset(glove_layers))).collect::<Vec<_>>()));
        let rig = match visual.as_ref().is_none_or(|v| !v.driver) {
            true => {
                let rig = Rig::load(crate::rig::DRIVER_ARMS, model.body.cockpit.grip().tube)?;
                let rig_layers = next_layers(&textures);
                textures.color.extend(rig.textures.color.iter().cloned());
                textures.orm.extend(rig.textures.orm.iter().cloned());
                textures.normal.extend(rig.textures.normal.iter().cloned());
                let bounds = (crate::rig::BOUNDS.0 + model.body.driver.at(), crate::rig::BOUNDS.1);
                let packed = rig
                    .meshes
                    .iter()
                    .map(|(m, sh)| Ok((packer.pack_skinned(&apex_render::skin::SkinnedMesh { bounds, ..m.clone() })?, sh.offset(rig_layers))))
                    .collect::<Result<Vec<_>, Box<dyn std::error::Error + Send + Sync>>>()?;
                Some((rig, packed))
            }
            false => None,
        };
        let textures = textures.pack()?;
        let textures = packer.upload_mesh_textures(&textures)?;
        let eye = visual.as_ref().filter(|v| v.driver).and_then(|v| v.eye).unwrap_or_else(|| model.body.eye());
        Ok(PreparedCar { model, packed, textures, numbers, look, cockpit_layers, eye, gloves: glove_ids, rig })
    }

    #[cfg(windows)]
    pub fn upload(renderer: &mut Renderer, prepared: PreparedCar) -> Self {
        let PreparedCar { model, packed, textures, numbers, look, cockpit_layers, eye, gloves, rig } = prepared;
        renderer.set_uploaded_mesh_textures(textures);
        let given = renderer.add_packed_meshes(packed);
        let mut it = given.iter().copied();
        let mut next = || it.next().expect("as many ids as meshes prepared");
        let body = BODY_MATERIALS.iter().map(|&mat| (next(), mat)).collect();
        let driver = DRIVER_MATERIALS.iter().map(|&mat| (next(), mat)).collect();
        let ids = Ids {
            body,
            driver,
            upper_arm: next(),
            tires: [next(), next()],
            rims: [next(), next()],
            spokes: [next(), next()],
            spoke_discs: [next(), next()],
            mirrors: [next(), next()],
            tube: next(),
            disc: next(),
            ball: next(),
            springs: [next(), next()],
            lens: next(),
            segment: next(),
        };
        let look = look.map(&|k: usize| given[k]);
        let gloves = gloves.map(|part| part.map(|l| l.into_iter().map(|(k, sh)| (given[k], sh)).collect()));
        let spring_length = [model.spring_length(0), model.spring_length(1)];
        let rig = rig.map(|(rig, packed)| {
            let pieces: Shaded<MeshId> = packed.into_iter().map(|(p, sh)| (renderer.add_packed_skin(p), sh)).collect();
            let meshes = pieces.iter().map(|p| p.0).collect();
            let work = rig.work();
            DriverRig { rig, pieces, meshes, work }
        });
        Self { model, ids, look, gloves, rig, numbers, cockpit_layers, eye, spring_length, rain_light: false }
    }

    pub fn pose_driver(&mut self, s: &Snapshot) -> Option<SkinPose<'_>> {
        if self.look.driver {
            return None;
        }
        let r = self.rig.as_mut()?;
        let body = &self.model.body;
        let c = &body.cockpit;
        let arms = crate::arms::pose_sized(s.steering_wheel_angle, c.hold(), c.wheel_shift(), c.grip(), c.column(), r.rig.size);
        r.rig.pose(&arms, body.driver.at(), &mut r.work);
        Some(SkinPose { meshes: &r.meshes, joints: &r.work.skin })
    }

    pub fn mesh_ids(&self) -> Vec<MeshId> {
        let i = &self.ids;
        let mut ids: Vec<MeshId> = i.body.iter().chain(&i.driver).map(|b| b.0).collect();
        ids.extend([i.upper_arm, i.tube, i.disc, i.ball, i.lens, i.segment]);
        for pair in [i.tires, i.rims, i.spokes, i.spoke_discs, i.mirrors, i.springs] {
            ids.extend(pair);
        }
        let m = &self.look;
        let lists = m.body.iter().chain(m.wheels.iter().flatten()).chain(m.steering_wheel.iter().map(|s| &s.1)).chain(std::iter::once(&m.glass));
        for list in lists {
            ids.extend(list.iter().map(|p| p.0));
        }
        ids.extend(m.mirrors.iter().flatten().map(|f| f.1));
        ids.extend(self.gloves.iter().flatten().flatten().map(|g| g.0));
        ids.extend(self.rig.iter().flat_map(|r| r.meshes.iter().copied()));
        ids
    }

    pub fn set_rain_light(&mut self, on: bool) {
        self.rain_light = on;
    }

    fn lamp(&self) -> Material {
        if self.rain_light { LAMP_LIT } else { LAMP }
    }

    pub fn eye(&self) -> Vec3 {
        self.eye
    }

    pub fn body(&self) -> Arc<Body> {
        self.model.body.clone()
    }

    pub fn steering_wheel(&self) -> Vec3 {
        let body = &self.model.body;
        crate::cockpit::WHEEL_CENTRE + body.driver.at() + body.cockpit.wheel_shift()
    }

    pub fn mirror_face(&self) -> Vec3 {
        match &self.look.mirrors {
            Some(m) => m[0].0.centre,
            None => mirror_frame(&self.model.body, 1.0).0,
        }
    }

    pub fn cockpit(&self) -> CockpitDraw {
        self.look.cockpit()
    }

    pub fn mirrors(&self, s: &Snapshot) -> [Mirror; 2] {
        let pose = s.pose();
        let lift = Vec3::new(0.0, 0.0, -self.model.cg_height);
        let faces = match &self.look.mirrors {
            Some(m) => m.map(|(f, _)| f),
            None => [1.0, -1.0].map(|side| {
                let (centre, right, up) = mirror_frame(&self.model.body, side);
                MirrorFace { centre, right, up, half: self.model.body.mirrors.half }
            }),
        };
        faces.map(|f| Mirror {
            center: pose.transform_point(f.centre + lift),
            right: s.orientation.rotate(f.right),
            up: s.orientation.rotate(f.up),
            half_width: f.half.0,
            half_height: f.half.1,
        })
    }

    fn layer(&self, number: u32) -> u16 {
        self.numbers.iter().position(|&n| n == number).unwrap_or(0) as u16
    }

    pub fn cockpit_layers(&self) -> TextureLayers {
        self.cockpit_layers
    }

    fn shade(&self, s: Shading) -> Material {
        match s {
            Shading::Plain(m) => m,
            Shading::RainLight { unlit, lit } => {
                if self.rain_light {
                    lit
                } else {
                    unlit
                }
            }
            Shading::Mirror => MIRROR_GLASS,
        }
    }

    pub fn instances(&self, s: &Snapshot, shutter: f64, out: &mut Vec<MeshInstance>) {
        let m = &self.model;
        let q = s.orientation;
        let pose = s.pose();
        let lift = Vec3::new(0.0, 0.0, -m.cg_height);
        let world = |p: Vec3| pose.transform_point(p + lift);
        match &self.look.body {
            Some(body) => {
                for &(id, sh) in body {
                    out.push(MeshInstance::new(id, world(Vec3::ZERO), q, self.shade(sh)));
                }
                if let Some((pivot, pieces)) = &self.look.steering_wheel {
                    let turn = Quat::from_axis_angle(Vec3::X, -s.steering_wheel_angle);
                    for &(id, sh) in pieces {
                        out.push(MeshInstance::new(id, world(pivot.translation), q * pivot.rotation * turn, self.shade(sh)));
                    }
                    self.wheel_display(s, Transform::new(pivot.translation, pivot.rotation * turn), out);
                }
                for &(id, sh) in &self.look.glass {
                    out.push(MeshInstance::new(id, world(Vec3::ZERO), q, self.shade(sh)));
                }
                if let Some(faces) = &self.look.mirrors {
                    for (k, (_, id)) in faces.iter().enumerate() {
                        out.push(MeshInstance::new(*id, world(Vec3::ZERO), q, Material::mirror(k as u32)));
                    }
                }
            }
            None => self.procedural_body(s, out),
        }
        if !self.look.driver {
            self.procedural_driver(s, out);
        }
        if !self.look.suspension {
            self.procedural_suspension(s, out);
        }
        match &self.look.wheels {
            Some(wheels) => {
                for (i, w) in s.wheels.iter().enumerate() {
                    let t = m.wheel_pose(i, w);
                    for &(id, sh) in &wheels[i / 2] {
                        out.push(MeshInstance::new(id, world(t.translation), q * t.rotation, self.shade(sh)));
                    }
                }
            }
            None => self.procedural_wheels(s, shutter, out),
        }
    }

    fn livery(&self, mat: Material, s: &Snapshot) -> Material {
        let layer = self.layer(s.number);
        if mat == LAMP {
            self.lamp()
        } else if mat == PAINT {
            paint_material(layer).worn(apex_render::Wear { layer: WEAR_LAYER, amount: s.wear.amounts() })
        } else if mat == SUIT {
            suit_material(layer)
        } else {
            mat
        }
    }

    fn world(&self, s: &Snapshot) -> impl Fn(Vec3) -> Vec3 {
        let pose = s.pose();
        let lift = Vec3::new(0.0, 0.0, -self.model.cg_height);
        move |p: Vec3| pose.transform_point(p + lift)
    }

    fn procedural_body(&self, s: &Snapshot, out: &mut Vec<MeshInstance>) {
        let q = s.orientation;
        let world = self.world(s);
        for &(id, mat) in &self.ids.body {
            out.push(MeshInstance::new(id, world(Vec3::ZERO), q, self.livery(mat, s)));
        }
        for (k, &id) in self.ids.mirrors.iter().enumerate() {
            out.push(MeshInstance::new(id, world(Vec3::ZERO), q, Material::mirror(k as u32)));
        }
    }

    fn procedural_driver(&self, s: &Snapshot, out: &mut Vec<MeshInstance>) {
        let m = &self.model;
        let ids = &self.ids;
        let q = s.orientation;
        let world = self.world(s);
        for &(id, mat) in &ids.driver {
            out.push(MeshInstance::new(id, world(Vec3::ZERO), q, self.livery(mat, s)));
        }
        let at = m.body.driver.at();
        let c = &m.body.cockpit;
        if let Some(r) = &self.rig {
            for &(id, sh) in &r.pieces {
                out.push(MeshInstance::new(id, world(Vec3::ZERO), q, self.shade(sh)));
            }
            return;
        }
        let [hands, sleeves] = &self.gloves;
        for ((arm, hand), sleeve) in crate::arms::pose(s.steering_wheel_angle, c.hold(), c.wheel_shift(), c.grip(), c.column()).into_iter().zip(hands).zip(sleeves) {
            out.push(MeshInstance::new(ids.upper_arm, world(arm.shoulder + at), q * arm.upper_arm(), SUIT));
            for &(id, sh) in sleeve {
                out.push(MeshInstance::new(id, world(arm.wrist + at), q * arm.forearm, self.shade(sh)));
            }
            for &(id, sh) in hand {
                out.push(MeshInstance::new(id, world(arm.grip + at), q * arm.hand, self.shade(sh)));
            }
        }
    }

    fn wheel_display(&self, s: &Snapshot, wheel: Transform, out: &mut Vec<MeshInstance>) {
        let d = &self.look.display;
        let q = s.orientation;
        let world = self.world(s);
        let place = |mark: &Mark, p: Vec3| world(wheel.transform_point(mark.frame.transform_point(p * mark.scale)));
        let count = d.shift_lights.len() as u32;
        for (i, mark) in d.shift_lights.iter().enumerate() {
            let mat = crate::cockpit::strip_light(s.rpm, s.rev_limit, i as u32, count).map_or(crate::cockpit::LENS_OFF, Material::emissive);
            let mut inst = MeshInstance::new(self.ids.lens, place(mark, Vec3::ZERO), q * wheel.rotation * mark.frame.rotation, mat);
            let k = crate::cockpit::WHEEL_LENS_SCALE * mark.scale;
            inst.scale = Vec3::new(k, k, k);
            out.push(inst);
        }
        if let Some(mark) = &d.gear_digit {
            for (on, (centre, size)) in crate::cockpit::gear_pattern(s.gear).iter().zip(crate::cockpit::digit_segments()) {
                let lit = if *on { crate::cockpit::SEGMENT_ON } else { crate::cockpit::SEGMENT_OFF };
                let mut inst = MeshInstance::new(self.ids.segment, place(mark, centre), q * wheel.rotation * mark.frame.rotation, lit);
                inst.scale = size * mark.scale;
                out.push(inst);
            }
        }
    }

    fn procedural_suspension(&self, s: &Snapshot, out: &mut Vec<MeshInstance>) {
        let m = &self.model;
        let ids = &self.ids;
        let q = s.orientation;
        let world = self.world(s);
        for i in 0..4 {
            let parts = m.corner_parts(i, &s.wheels);
            for l in &parts.links {
                let d = l.b - l.a;
                let Some(dir) = d.try_normalize() else { continue };
                if l.part == Part::Disc {
                    let disc = Material { emissive: s.wheels[i].disc_glow, ..DISC };
                    out.push(MeshInstance::new(ids.disc, world(l.a), q * z_to(dir), disc));
                    continue;
                }
                let mut inst = MeshInstance::new(ids.tube, world(l.a), q * z_to(dir), material(l.part));
                inst.scale = Vec3::new(l.radius, l.radius, d.length());
                out.push(inst);
            }
            for &(p, r) in &parts.joints {
                let mut inst = MeshInstance::new(ids.ball, world(p), q, JOINT);
                inst.scale = Vec3::new(r, r, r);
                out.push(inst);
            }
            let (lo, hi) = parts.spring;
            if let Some(dir) = (hi - lo).try_normalize() {
                let len = SPRING_SPAN * (hi - lo).length();
                let mut inst = MeshInstance::new(ids.springs[i / 2], world(hi - dir * len), q * z_to(dir), SPRING);
                inst.scale = Vec3::new(1.0, 1.0, len / self.spring_length[i / 2]);
                out.push(inst);
            }
        }
    }

    fn procedural_wheels(&self, s: &Snapshot, shutter: f64, out: &mut Vec<MeshInstance>) {
        let m = &self.model;
        let ids = &self.ids;
        let q = s.orientation;
        let pose = s.pose();
        let lift = Vec3::new(0.0, 0.0, -m.cg_height);
        let world = |p: Vec3| pose.transform_point(p + lift);
        let layer = self.layer(s.number);
        for (i, w) in s.wheels.iter().enumerate() {
            let t = m.wheel_pose(i, w);
            let (pos, rot) = (world(t.translation), q * t.rotation);
            out.push(MeshInstance::new(ids.tires[i / 2], pos, rot, tire_material(layer)));
            out.push(MeshInstance::new(ids.rims[i / 2], pos, rot, dusty(RIM, s.wear.dust())));
            if spokes_blurred(w.omega, shutter) {
                let blur = ALLOY.spokes((w.omega * shutter) as f32, m.body.rims.spokes, m.body.rims.spoke_half_width as f32);
                out.push(MeshInstance::new(ids.spoke_discs[i / 2], pos, rot, blur));
            } else {
                out.push(MeshInstance::new(ids.spokes[i / 2], pos, rot, ALLOY));
            }
        }
    }
}

impl ModelParts<usize> {
    fn with_layers(self, base: TextureLayers) -> Self {
        let shift = |l: Vec<(usize, Shading)>| l.into_iter().map(|(k, s)| (k, s.offset(base))).collect::<Vec<_>>();
        ModelParts {
            body: self.body.map(shift),
            wheels: self.wheels.map(|w| w.map(shift)),
            steering_wheel: self.steering_wheel.map(|(p, l)| (p, shift(l))),
            glass: shift(self.glass),
            mirrors: self.mirrors,
            driver: self.driver,
            suspension: self.suspension,
            display: self.display,
        }
    }
}

fn material(part: Part) -> Material {
    match part {
        Part::Arm | Part::Upright => ARM,
        Part::Frame => FRAME,
        Part::Rod => ROD,
        Part::Damper => DAMPER,
        Part::Shaft => CASTING,
        Part::Disc => DISC,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    fn def() -> CarDefinition {
        CarDefinition::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data"), "cars/ff1600_placeholder.toml").unwrap()
    }

    fn model() -> CarModel {
        CarModel::new(&def()).unwrap()
    }

    fn f4_standin() -> CarDefinition {
        let mut d = def();
        let p = &mut d.params;
        (p.geometry.wheelbase, p.geometry.track_front, p.geometry.track_rear) = (2.75, 1.50, 1.45);
        (p.mass.weight_front, p.mass.cg_height) = (0.42, 0.29);
        for (tire, radius, tread) in [(&mut d.front_tire, 0.270, 0.205), (&mut d.rear_tire, 0.290, 0.245)] {
            let t = std::sync::Arc::make_mut(tire);
            (t.mf.unloaded_radius, t.structure.tread_width) = (radius, tread);
        }
        if let Some(r) = &mut p.rollover {
            r.points = F4_ROLLOVER.to_vec();
        }
        d.visual_body = Some(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/visual/bodies/f4.toml"));
        d
    }

    const F4_ROLLOVER: [[f64; 3]; 6] = [[1.90, 0.0, 1.03], [1.115, 0.0, 0.944], [1.815, 0.27, 0.62], [1.815, -0.27, 0.62], [-0.865, 0.0, 0.25], [3.345, 0.0, 0.40]];

    fn every_car() -> Vec<(String, CarDefinition)> {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let mut cars: Vec<(String, CarDefinition)> = std::fs::read_dir(data.join("cars"))
            .unwrap()
            .filter_map(|e| {
                let file = format!("cars/{}", e.unwrap().file_name().to_string_lossy());
                CarDefinition::load(&data, &file).ok().map(|d| (file, d))
            })
            .collect();
        cars.push(("the F4 stand-in".into(), f4_standin()));
        cars
    }

    fn wheel(travel: f64, camber: f64, steer: f64, spin: f64) -> WheelState {
        WheelState { travel, camber, steer, spin, ..WheelState::default() }
    }

    fn close(a: Vec3, b: Vec3, tol: f64) -> bool {
        (a - b).length() < tol
    }

    #[test]
    fn every_part_is_closed_with_unit_outward_normals() {
        let m = model();
        let p = parts(&m);
        let kit_in_the_body = m.body.part.iter().any(|part| part.finish() == Finish::Kit);
        for (name, m) in p.all() {
            if name == "kit" && !kit_in_the_body {
                assert_eq!(m.triangle_count(), 0, "kit: drawn from the body file's kit parts alone");
                continue;
            }
            assert!(m.triangle_count() > 0, "{name}: empty");
            assert!(m.signed_volume() > 0.0, "{name} inside out");
            assert!(m.min_normal_agreement() > 0.0, "{name}: a normal points inwards");
            assert!(m.max_normal_length_error() < 1e-5, "{name}: normals not unit");
            assert_eq!(m.degenerate_triangles(), 0, "{name}: degenerate triangles");
            assert_eq!(m.open_edges(), 0, "{name}: not closed");
            assert!(m.vertices.iter().all(|v| v.position.iter().chain(&v.normal).all(|c| c.is_finite())), "{name}: not finite");
        }
    }

    fn closed(name: &str, m: &Mesh) {
        assert!(m.triangle_count() > 0, "{name}: empty");
        assert!(m.signed_volume() > 0.0, "{name} inside out");
        assert!(m.min_normal_agreement() > 0.0, "{name}: a normal points inwards");
        assert_eq!(m.open_edges(), 0, "{name}: not closed");
    }

    #[test]
    fn wings_plates_and_tubes_are_closed_where_the_data_puts_them() {
        let wing = Wing { finish: Finish::Kit, mirror: true, y: 0.5, x: 2.0, z: 0.1, chord: 0.3, span: 0.4, angle_deg: 8.0, thickness: 0.1, camber: 0.05 };
        for side in [1.0, -1.0] {
            let m = wing_mesh(&wing, side);
            closed("wing", &m);
            let (lo, hi) = m.bounds();
            assert!((lo.y - (side * 0.5 - 0.2)).abs() < 1e-6 && (hi.y - (side * 0.5 + 0.2)).abs() < 1e-6, "span {lo:?} .. {hi:?}");
            assert!(hi.x <= 2.0 + 0.01 && lo.x > 2.0 - 0.3 - 0.01, "chord back from the leading edge: {lo:?} .. {hi:?}");
        }
        let te = wing_mesh(&wing, 1.0).vertices.iter().min_by(|a, b| a.position[0].total_cmp(&b.position[0])).unwrap().position;
        assert!(f64::from(te[2]) > 0.1 + 0.3 * 8f64.to_radians().psin() - 0.01, "the trailing edge up: {te:?}");
        let mid = |m: &Mesh| m.vertices.iter().filter(|v| (f64::from(v.position[0]) - 1.85).abs() < 0.02).map(|v| f64::from(v.position[2])).fold(f64::MIN, f64::max);
        let flat = Wing { camber: 0.0, angle_deg: 0.0, ..wing };
        let cambered = Wing { angle_deg: 0.0, ..wing };
        assert!(mid(&wing_mesh(&cambered, 1.0)) < mid(&wing_mesh(&flat, 1.0)), "camber bows the wing down");
        let plate = Plate { finish: Finish::Plain, mirror: true, y: 0.6, thickness: 0.01, outline: vec![[2.0, 0.05], [2.3, 0.05], [2.3, 0.3], [2.05, 0.25]] };
        let m = plate_mesh(&plate, -1.0);
        closed("plate", &m);
        let (lo, hi) = m.bounds();
        assert!((lo.y + 0.605).abs() < 1e-6 && (hi.y + 0.595).abs() < 1e-6 && (lo.x - 2.0).abs() < 1e-6 && (hi.z - 0.3).abs() < 1e-6, "{lo:?} .. {hi:?}");
        let tubes = Tubes { finish: Finish::Dark, mirror: true, radius: 0.02, segments: Some(10), smooth: false, points: vec![[0.0, 0.3, 0.5], [0.2, 0.2, 0.9], [0.5, 0.0, 0.8]] };
        for smooth in [false, true] {
            let m = tubes_mesh(&Tubes { smooth, ..tubes.clone() }, -1.0, FULL);
            closed("tubes", &m);
            assert!(m.min_normal_agreement() > 0.5, "smooth {smooth}: normals across the faces");
            assert!(m.bounds().1.y < 0.0 + 0.021 && m.bounds().0.y < -0.3, "mirrored");
        }
        let bend = catmull_rom(&[Vec3::ZERO, Vec3::new(0.2, 0.2, 0.0), Vec3::new(0.4, 0.0, 0.0)], SMOOTH_STEPS);
        assert_eq!(bend.len(), 2 * SMOOTH_STEPS + 1);
        assert!(close(bend[SMOOTH_STEPS], Vec3::new(0.2, 0.2, 0.0), 1e-12) && close(bend[0], Vec3::ZERO, 1e-12) && close(bend[2 * SMOOTH_STEPS], Vec3::new(0.4, 0.0, 0.0), 1e-12), "through every point");
        let turn = |i: usize| (bend[i + 1] - bend[i]).try_normalize().unwrap().dot((bend[i + 2] - bend[i + 1]).try_normalize().unwrap());
        let sharpest = (0..bend.len() - 2).map(turn).fold(1.0, f64::min);
        assert!(sharpest > 0.9, "a kink at the bend: {sharpest}");
    }

    #[test]
    fn the_rollover_points_sit_on_the_drawn_body() {
        for (file, def) in every_car() {
            let Some(rollover) = &def.params.rollover else { continue };
            let m = CarModel::new(&def).unwrap();
            let p = parts(&m);
            let body: Vec<Vec3> = p.drawn().iter().flat_map(|mesh| mesh.vertices.iter()).map(|v| Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2]))).collect();
            for &[behind, y, z] in &rollover.points {
                let point = Vec3::new(m.axle_x[0] - behind, y, z);
                let gap = body.iter().map(|&q| (q - point).length()).fold(f64::MAX, f64::min);
                assert!(gap < 0.05, "{file}: rollover point {:?} is {gap:.3} m from the drawn body", [behind, y, z]);
            }
        }
    }

    #[test]
    fn wheels_match_the_car_file() {
        let (d, m) = (def(), model());
        let p = parts(&m);
        for (a, tire) in [(0, &d.front_tire), (1, &d.rear_tire)] {
            let (lo, hi) = p.tires[a].bounds();
            assert!((hi.z - tire.mf.unloaded_radius).abs() < 1e-3 && (lo.z + tire.mf.unloaded_radius).abs() < 1e-3);
            let width = hi.y - lo.y;
            assert!(width > tire.structure.tread_width && width < 1.2 * tire.structure.tread_width, "section width {width}");
            let rim_r = p.rims[a].vertices.iter().map(|v| f64::from(v.position[0]).phypot(f64::from(v.position[2]))).fold(0.0, f64::max);
            let rim_radius = m.body.rims.radius();
            assert!(rim_r < rim_radius && rim_r > rim_radius - 0.01);
            let mean_y = |m: &Mesh| m.vertices.iter().map(|v| f64::from(v.position[1])).sum::<f64>() / m.vertices.len() as f64;
            assert!(mean_y(&p.rims[a]) > 0.01, "rim face at {}", mean_y(&p.rims[a]));
            let spoke_out = p.spokes[a].vertices.iter().map(|v| f64::from(v.position[1])).fold(f64::MIN, f64::max);
            let disc_y = mean_y(&p.spoke_discs[a]);
            assert!(disc_y > spoke_out && disc_y < spoke_out + 0.001, "disc at {disc_y}, spokes to {spoke_out}");
            let reach = |m: &Mesh| m.vertices.iter().map(|v| f64::from(v.position[0]).phypot(f64::from(v.position[2]))).fold(0.0, f64::max);
            assert!((reach(&p.spoke_discs[a]) - reach(&p.spokes[a])).abs() < 0.002);
        }
        assert_eq!(m.axle_x[0] - m.axle_x[1], d.params.geometry.wheelbase);
        assert_eq!(m.track, [d.params.geometry.track_front, d.params.geometry.track_rear]);
    }

    #[test]
    fn body_fits_between_the_wheels() {
        for (file, d) in every_car() {
            body_fits(&file, &d);
        }
    }

    fn body_fits(file: &str, d: &CarDefinition) {
        let m = CarModel::new(d).unwrap();
        let p = parts(&m);
        let lock = d.params.steering.max_wheel_angle_deg.to_radians();
        let (mut lo, mut hi) = (Vec3::new(f64::MAX, f64::MAX, f64::MAX), Vec3::new(f64::MIN, f64::MIN, f64::MIN));
        for mesh in p.drawn() {
            for v in &mesh.vertices {
                let q = Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2]));
                lo = Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
                hi = Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
                assert!(q.z > 0.02, "bodywork scrapes the ground at {q:?}");
                for i in 0..4 {
                    let a = i / 2;
                    let steers: &[f64] = if a == 0 { &[0.0, lock, -lock] } else { &[0.0] };
                    for &steer in steers {
                        for travel in [-0.04, 0.0, 0.04] {
                            let t = m.wheel_pose(i, &wheel(travel, 0.0, steer, 0.0));
                            let local = t.inverse_transform_point(q);
                            let (r, hw) = (m.tires[a].outer_radius + 0.01, 0.5 * m.tires[a].width + 0.01);
                            let inside = local.x.phypot(local.z) < r && local.y.abs() < hw;
                            assert!(!inside, "{file}: bodywork at {q:?} inside wheel {i} (steer {steer:.2}, travel {travel})");
                        }
                    }
                }
            }
        }
        let [xf, xr] = m.axle_x;
        assert!(hi.x > xf + m.tires[0].outer_radius && hi.x < xf + 1.0, "{file}: nose at {}", hi.x);
        assert!(lo.x < xr - m.tires[1].outer_radius && lo.x > xr - 1.0, "{file}: tail at {}", lo.x);
        let outer = (0.5 * m.track[1] + 0.5 * m.tires[1].width).max(0.5 * m.track[0] + 0.5 * m.tires[0].width);
        assert!(hi.y < outer + 0.02 && (hi.y + lo.y).abs() < 1e-3, "{file}: body half width {}", hi.y);
        let (hc, hr) = m.body.helmet();
        assert!(hi.z > hc.z + hr + 0.05, "{file}: the roll structure clears the helmet");
    }

    #[test]
    fn the_formula_ford_keeps_its_body_between_the_wheels() {
        let m = model();
        let inner = (0.5 * m.track[1] - 0.5 * m.tires[1].width).min(0.5 * m.track[0] - 0.5 * m.tires[0].width);
        let hi = parts(&m).drawn().iter().flat_map(|mesh| mesh.vertices.iter()).map(|v| f64::from(v.position[1])).fold(f64::MIN, f64::max);
        assert!(hi < inner, "body half width {hi}");
    }

    #[test]
    fn the_f4_body_has_its_class_proportions() {
        let m = CarModel::new(&f4_standin()).unwrap();
        let p = parts(&m);
        let (mut lo, mut hi) = (Vec3::new(f64::MAX, f64::MAX, f64::MAX), Vec3::new(f64::MIN, f64::MIN, f64::MIN));
        for v in p.drawn().iter().flat_map(|mesh| mesh.vertices.iter()) {
            let q = Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2]));
            lo = Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
            hi = Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
        }
        let length = hi.x - lo.x;
        let width = (2.0 * hi.y).max(m.track[0] + m.tires[0].width);
        assert!((4.5..4.75).contains(&length), "{length:.3} m long");
        assert!((1.68..1.80).contains(&width), "{width:.3} m wide");
        assert!(hi.z < 1.10, "{:.3} m tall", hi.z);
        let (hc, hr) = m.body.helmet();
        let (eye, helmet) = (m.body.eye(), hc);
        assert!((eye - helmet).length() < hr - 0.03, "the eye in the helmet");
        let halo = m.body.part.iter().filter(|part| part.finish() == Finish::Kit && matches!(part, BodyPart::Tubes(t) if t.smooth)).count();
        assert_eq!(halo, 2, "a halo: hoop and pillar");
        let wings = m.body.part.iter().filter(|part| matches!(part, BodyPart::Wing(_))).count();
        assert!(wings >= 3, "front and rear wings, multi-element");
    }

    #[test]
    fn the_spoke_blur_matches_the_spokes() {
        let m = model();
        let p = parts(&m);
        let (rb, _) = rim_size(&m.tires[0]);
        let rims = m.body.rims;
        for k in 0..rims.spokes {
            let a = TAU * f64::from(k) / f64::from(rims.spokes);
            let r = 0.5 * (rims.spoke_from + rb);
            assert_eq!(apex_render::effects::spoke_coverage(a, r, rims.spokes, rims.spoke_half_width, 0.0), 1.0);
            let near = p.spokes[0].vertices.iter().any(|v| {
                let (x, z) = (f64::from(v.position[0]), f64::from(v.position[2]));
                (x.patan2(z).rem_euclid(TAU) - a).abs() < 0.3 && x.phypot(z) > r
            });
            assert!(near, "spoke {k}");
        }
        let shutter = 1.0 / 240.0;
        assert!(!spokes_blurred(20.0, shutter) && spokes_blurred(40.0, shutter) && spokes_blurred(-40.0, shutter));
    }

    #[test]
    fn the_mirrors_look_back_along_the_car() {
        let body = Body::standard();
        let eye = body.eye();
        for side in [1.0, -1.0] {
            let (face, right, up) = mirror_frame(&body, side);
            let n = right.cross(up);
            assert!((n.length() - 1.0).abs() < 1e-12 && right.dot(up).abs() < 1e-12);
            assert!(up.z > 0.95 && right.z.abs() < 1e-12, "upright, level");
            let d = (face - eye).try_normalize().unwrap();
            let seen = d - n * (2.0 * d.dot(n));
            assert!(seen.x < -0.99 && seen.y * side > 0.0 && seen.z.abs() < 0.05, "side {side}: sees along {seen:?}");
            assert!((eye - face).dot(n) > 0.0, "faces the eye");
            let rot = mirror_rotation(&body, side);
            assert!((rot.rotate(Vec3::X) + n).length() < 1e-9 && (rot.rotate(Vec3::Z) - up).length() < 1e-9);
        }
        let ((l, ..), (r, ..)) = (mirror_frame(&body, 1.0), mirror_frame(&body, -1.0));
        assert!((l.y + r.y).abs() < 1e-12 && l.x == r.x && l.z == r.z);
    }

    #[test]
    fn wheel_pose_follows_steer_spin_travel_and_camber() {
        let m = model();
        for i in 0..4 {
            let s = side(i);
            let rest = m.wheel_pose(i, &wheel(0.0, 0.0, 0.0, 0.0));
            assert!(close(rest.translation, m.design_patch(i) + Vec3::new(0.0, 0.0, m.radius[i / 2]), 1e-9), "corner {i}: {:?}", rest.translation);
            assert!(rest.rotation.rotate(Vec3::Y).y * s > 0.99);

            let bump = m.wheel_pose(i, &wheel(0.03, 0.0, 0.0, 0.0));
            assert!((bump.translation.z - rest.translation.z - 0.03).abs() < 1e-3);

            let leaned = m.wheel_pose(i, &wheel(0.0, 0.05, 0.0, 0.0));
            let top = leaned.rotation.rotate(Vec3::Z);
            assert!((top.y - 0.05f64.psin()).abs() < 1e-9 && top.x.abs() < 1e-9);

            let spun = m.wheel_pose(i, &wheel(0.0, 0.0, 0.0, FRAC_PI_2));
            assert!(close(spun.rotation.rotate(Vec3::Z), Vec3::X, 1e-9), "corner {i}");
            assert!(close(spun.rotation.rotate(Vec3::Y), rest.rotation.rotate(Vec3::Y), 1e-9));

            let steered = m.wheel_pose(i, &wheel(0.0, 0.0, 0.3, 0.0));
            let axle = steered.rotation.rotate(Vec3::Y) * s;
            let heading = (-axle.x).patan2(axle.y);
            assert!((heading - 0.3).abs() < 1e-9, "corner {i}: heading {heading}");
            if i < 2 {
                let moved = steered.translation - rest.translation;
                assert!(moved.length() > 0.005 && moved.length() < 0.05, "corner {i}: hub moved {moved:?}");
                assert!(moved.x * s < 0.0, "left hub moves back on left steer");
            }
        }
    }

    #[test]
    fn wheels_stay_on_the_ground_as_the_body_moves() {
        use apex_vehicle::{Car, Controls};
        let m = model();
        let mut car = Car::new(def());
        car.set_speed(25.0);
        let mut snap = Snapshot::default();
        let dt = 1.0 / 1000.0;
        let mut t = 0.0;
        let check = |snap: &Snapshot, what: &str| {
            let pose = snap.pose();
            for (i, w) in snap.wheels.iter().enumerate() {
                let wp = m.wheel_pose(i, w);
                let centre = pose.transform_point(wp.translation - Vec3::new(0.0, 0.0, m.cg_height));
                let axle = (snap.orientation * wp.rotation).rotate(Vec3::Y);
                let down = (Vec3::new(0.0, 0.0, -1.0) - axle * -axle.z).try_normalize().unwrap();
                let bottom = centre + down * m.tires[i / 2].outer_radius;
                assert!(bottom.z < 0.002 && bottom.z > -0.03, "{what}: wheel {i} bottom at {:.4} m", bottom.z);
            }
        };
        for (controls, steps, what) in [
            (Controls { throttle: 0.3, ..Default::default() }, 1500, "cruising"),
            (Controls { steering_wheel_angle: 0.3, throttle: 0.3, ..Default::default() }, 1200, "cornering"),
            (Controls { brake: 0.8, ..Default::default() }, 300, "braking"),
        ] {
            for _ in 0..steps {
                let out = car.step(&controls, dt);
                t += dt;
                snap = Snapshot::of(&car, &out, &controls, t, &snap);
            }
            check(&snap, what);
            if what == "braking" {
                let nose = snap.orientation.rotate(Vec3::X);
                assert!(nose.z < -0.002, "nose down on the brakes: {nose:?}");
                assert!(snap.wheels[0].travel > snap.wheels[2].travel, "fronts in bump, rears in droop");
            }
            if what == "cornering" {
                assert!(snap.orientation.rotate(Vec3::Y).z > 0.0);
                assert!(snap.wheels[1].travel > snap.wheels[0].travel);
                assert!(snap.wheels[0].steer > 0.0 && snap.wheels[1].steer > 0.0);
            }
        }
        assert!(snap.wheels.iter().all(|w| (0.0..TAU).contains(&w.spin)));
    }

    #[test]
    fn spin_angle_integrates_the_wheel_speed() {
        use apex_vehicle::{Car, Controls};
        let mut car = Car::new(def());
        car.set_speed(20.0);
        let out = car.step(&Controls::default(), 1e-3);
        let a = Snapshot::of(&car, &out, &Controls::default(), 1.0, &Snapshot::default());
        let omega = a.wheels[0].omega;
        assert!(omega > 60.0, "rolling forward at 20 m/s: {omega}");
        let mut b = Snapshot::of(&car, &out, &Controls::default(), 1.01, &a);
        assert!((b.wheels[0].spin - (a.wheels[0].spin + omega * 0.01).rem_euclid(TAU)).abs() < 1e-9);
        let held = b.wheels[0].spin;
        b = Snapshot::of(&car, &out, &Controls::default(), 0.0, &b);
        assert_eq!(b.wheels[0].spin, held);
    }

    #[test]
    fn suspension_follows_the_travel() {
        let m = model();
        for i in 0..4 {
            let at = |travel: f64| {
                let mut w = [WheelState::default(); 4];
                w[i].travel = travel;
                m.corner_parts(i, &w)
            };
            let (rest, bump) = (at(0.0), at(0.04));
            assert_eq!(rest.links.len(), bump.links.len());
            for (r, b) in rest.links.iter().zip(&bump.links).filter(|(l, _)| l.part == Part::Arm).take(4) {
                assert!(close(r.b, b.b, 1e-12), "pivot moved");
                assert!(b.a.z - r.a.z > 0.03, "ball joint rises");
                let stretch = ((r.b - r.a).length() - (b.b - b.a).length()).abs();
                assert!(stretch < 2e-3, "corner {i}: arm stretched {stretch}");
            }
            let len = |p: &CornerParts| (p.spring.1 - p.spring.0).length();
            assert!(len(&bump) < len(&rest) - 0.005, "corner {i}: damper {} -> {}", len(&rest), len(&bump));
            for p in [&rest, &bump] {
                assert!(p.links.iter().all(|l| l.a.x.is_finite() && l.b.z.is_finite() && l.radius > 0.0));
            }
        }
        let rod = |travel: f64| {
            let mut w = [WheelState::default(); 4];
            w[0].travel = travel;
            let p = m.corner_parts(0, &w);
            let l = p.links.iter().find(|l| l.part == Part::Rod).unwrap();
            (l.b.y - l.a.y).phypot(l.b.z - l.a.z)
        };
        for travel in [0.04, -0.03] {
            assert!((rod(travel) - rod(0.0)).abs() < 1e-9, "pushrod {} -> {}", rod(0.0), rod(travel));
        }
    }

    #[test]
    fn the_arms_and_tie_rods_run_between_their_hardpoints() {
        let m = model();
        for i in 0..4 {
            let at = |travel: f64, steer: f64| {
                let mut w = [WheelState::default(); 4];
                w[i].travel = travel;
                w[i].steer = steer;
                m.corner_parts(i, &w)
            };
            let arms = |p: &CornerParts| p.links.iter().filter(|l| l.part == Part::Arm).take(4).map(|l| (l.b - l.a).length()).collect::<Vec<_>>();
            let tie_rod = |p: &CornerParts| *p.links.iter().rfind(|l| l.part == Part::Rod).unwrap();
            let rest = at(0.0, 0.0);
            let turn = if i < 2 { 0.15 } else { 0.0 };
            for (travel, steer) in [(0.035, 0.0), (-0.03, 0.0), (0.0, turn), (0.02, -turn)] {
                let p = at(travel, steer);
                for (a, b) in arms(&rest).into_iter().zip(arms(&p)) {
                    assert!((a - b).abs() < 1e-9, "corner {i}: an arm stretched {a} -> {b}");
                }
                let (r, t) = (tie_rod(&rest), tie_rod(&p));
                assert!(((r.b - r.a).length() - (t.b - t.a).length()).abs() < 1e-9, "corner {i}: the tie rod stretched");
                assert!((t.b.x - r.b.x).abs() < 1e-12 && (t.b.z - r.b.z).abs() < 1e-12, "corner {i}: the inner joint slides along the rack");
            }
            if i < 2 {
                let (r, t) = (tie_rod(&rest), tie_rod(&at(0.0, 0.15)));
                assert!((t.a - r.a).length() > 0.01 && (t.b.y - r.b.y).abs() > 0.005, "corner {i}: steering moves the rod and the rack");
            }
        }
    }

    #[test]
    fn the_corners_fit_their_parts() {
        let mut most = (0, 0);
        for (_, d) in every_car() {
            let m = CarModel::new(&d).unwrap();
            for i in 0..4 {
            let count = |travel: f64, steer: f64| {
                let w = [wheel(travel, 0.02, steer, 1.0); 4];
                let p = m.corner_parts(i, &w);
                (p.links.len(), p.joints.len())
            };
            let n = count(0.0, 0.0);
            for (travel, steer) in [(0.05, 0.3), (-0.04, -0.3)] {
                assert_eq!(count(travel, steer), n, "corner {i}");
            }
            most = (most.0.max(n.0), most.1.max(n.1));
            }
        }
        assert_eq!(most, (CORNER_LINKS, CORNER_JOINTS));
    }

    #[test]
    fn materials_suit_the_parts() {
        use apex_render::Detail;
        let all = BODY_MATERIALS.iter().chain(&[ALLOY, RIM, ARM, JOINT, SPRING, DAMPER, ROD, DISC, MIRROR_GLASS]);
        for m in all {
            assert!(m.base_color.iter().all(|c| (0.0..=1.0).contains(c)) && (0.0..=1.0).contains(&m.roughness), "{m:?}");
            assert!(m.metallic == 0.0 || m.metallic == 1.0, "{m:?}");
            assert_eq!(m.emissive, [0.0; 3], "{m:?}");
        }
        for metal in [FRAME, CASTING, EXHAUST, ALLOY, RIM, ARM, JOINT, ROD, DISC] {
            assert_eq!(metal.metallic, 1.0);
        }
        assert!(material(Part::Arm).detail == Detail::Brushed && material(Part::Upright) == ARM);
        assert!(RIM.detail == Detail::Turned && RIM.detail_params[1] == GrainAxis::Y as u8 as f32);
        assert!(material(Part::Disc).detail == Detail::Turned && DISC.detail_params[1] == 0.0);
        const { assert!(PAINT.clearcoat == 1.0 && matches!(KIT.detail, apex_render::Detail::Carbon)) };
        assert!(paint_material(0).clearcoat == 1.0 && paint_material(3).detail == Detail::Textured && paint_material(3).detail_params[0] == 3.0);
        assert!(SEAT.detail == Detail::Carbon && SEAT.clearcoat == 1.0 && SEAT.base_color[0] < 0.1);
        const { assert!(VISOR.roughness < 0.1 && VISOR.base_color[0] < 0.03 && VISOR.metallic == 0.0) };
        assert!(LAMP.emissive == [0.0; 3] && LAMP_LIT.emissive[0] > 1.0 && LAMP_LIT.emissive[0] > 20.0 * LAMP_LIT.emissive[1]);

        let m = model();
        let p = parts(&m);
        let (ulo, uhi) = p.seat.vertices.iter().fold((f32::MAX, f32::MIN), |(lo, hi), v| (lo.min(v.uv[0]), hi.max(v.uv[0])));
        assert!(uhi - ulo > 0.3, "seat uv {ulo} .. {uhi}");
        let (hc, hr) = HELMET;
        let mut proud = 0;
        for v in &p.visor.vertices {
            let q = Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2]));
            if (q - hc).length() > hr {
                proud += 1;
                assert!(q.x > hc.x + 0.08, "visor out of the helmet at {q:?}");
            }
        }
        assert!(proud > 20, "{proud} visor vertices show");
        let e = crate::cockpit::EYE - VISOR_CENTRE;
        assert!((e.x / VISOR_HALF.x).powi(2) + (e.y / VISOR_HALF.y).powi(2) + (e.z / VISOR_HALF.z).powi(2) < 0.8, "eye outside the visor");
        assert!(p.tires[0].vertices.iter().all(|v| v.color == [1.0; 3]));
    }

    #[test]
    fn a_model_leaves_the_sim_what_it_does_not_bring() {
        let mut look = ModelParts::<usize>::procedural();
        assert_eq!(look.cockpit(), CockpitDraw::ALL, "no model: the sim's driver, harness and wheel kit");
        look.body = Some(Vec::new());
        assert_eq!(look.cockpit(), CockpitDraw::ALL, "a body alone: the sim's wheel kit in it");
        look.steering_wheel = Some((Transform::IDENTITY, Vec::new()));
        assert_eq!(look.cockpit(), CockpitDraw { harness: true, wheel: false }, "the model's wheel, the sim's driver in his harness");
        look.driver = true;
        assert_eq!(look.cockpit(), CockpitDraw { harness: false, wheel: false }, "the model's own driver");
    }

    #[test]
    fn the_driver_is_drawn_apart_from_the_bodywork() {
        let m = CarModel::new(&f4_standin()).unwrap();
        let p = parts(&m);
        let (hc, hr) = m.body.helmet();
        let within = |mesh: &Mesh, r: f64| mesh.vertices.iter().any(|v| (Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2])) - hc).length() < r);
        assert!(within(&p.helmet, hr + 0.001) && !within(&p.paint, hr + 0.003), "the helmet shell is the driver's, not the paint's");
        let back = p.hans.bounds();
        assert!(back.1.z < hc.z && back.0.x < hc.x - hr, "the HANS below the helmet, its back behind it: {back:?}");
        assert_eq!(p.driver().len(), DRIVER_MATERIALS.len());
        assert_eq!(p.body().len(), BODY_MATERIALS.len());
    }

    #[test]
    fn a_models_eye_and_wheel_seat_the_driver_and_the_rest_is_checked() {
        let m = CarModel::new(&f4_standin()).unwrap();
        let mount = crate::cockpit::wheel_mount();
        let (eye, wheel) = (Vec3::new(0.4, 0.0, 0.7), Vec3::new(0.85, 0.0, 0.58));
        let model = |at: Vec3, turn: Quat, driver: bool| VisualModel { steering_wheel: Some((Transform::new(at, turn), Vec::new())), eye: Some(eye), driver, ..VisualModel::default() };
        let upright = Quat::from_axis_angle(Vec3::Y, -0.03);
        let body = m.body.seated(Some(eye), Some(Transform::new(wheel, upright)), None);
        assert!((body.eye() - eye).length() < 1e-12, "the eye where the model puts it");
        assert_eq!(body.cockpit.column(), upright, "the arms hold the wheel on the model's own column");
        assert_eq!(m.body.cockpit.column(), mount, "a kit's wheel on the sim's column");
        let held = crate::cockpit::WHEEL_CENTRE + body.driver.at() + body.cockpit.wheel_shift();
        assert!((held - wheel).length() < 1e-12, "the hands on the model's wheel: {held:?}");
        assert!(fit_warnings(&body, &model(wheel, mount, false)).is_empty());
        let off = fit_warnings(&body, &model(wheel + Vec3::new(0.0, 0.05, 0.0), mount, false));
        assert!(off.len() == 1 && off[0].contains("50 mm"), "{off:?}");
        assert!(fit_warnings(&body, &model(wheel, upright, false)).is_empty(), "a wheel at its own angle");
        assert!(fit_warnings(&m.body, &model(wheel + Vec3::new(0.0, 0.2, 0.0), mount, true)).is_empty(), "the model's own driver holds its own wheel");
    }

    #[test]
    fn the_helmet_trim_turns_every_face_from_the_eye_wherever_the_head_moves() {
        for (name, def) in every_car() {
            let car = CarModel::new(&def).unwrap();
            let p = parts(&car);
            let eye = crate::cockpit::EYE + car.body.driver.at();
            let reach = crate::head::MAX_OFFSET;
            assert!(p.trim.triangle_count() > 200, "{name}: {} trim triangles left to see from outside", p.trim.triangle_count());
            for t in p.trim.indices.as_chunks::<3>().0 {
                let [a, b, c] = t.map(|i| {
                    let q = p.trim.vertices[i as usize].position;
                    Vec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2]))
                });
                let n = (b - a).cross(c - a);
                for corner in 0..8 {
                    let bit = |k: u32| if corner >> k & 1 == 1 { reach } else { -reach };
                    let head = eye + Vec3::new(bit(0), bit(1), bit(2));
                    assert!(n.dot(head - a) < 0.0, "{name}: a trim face at {a:?} faces the eye at {head:?}");
                }
            }
        }
    }

    #[test]
    fn the_livery_is_printed_where_it_belongs() {
        let m = model();
        let layout = skin_layout(&m);
        assert_eq!(layout.size, SKIN_SIZE);
        assert!(layout.density > 380.0, "{} texels per metre", layout.density);
        let panels = panel_meshes(&m, FULL);
        for (k, (panel, mesh)) in panels.iter().enumerate() {
            let r = layout.regions[k];
            let mapped = layout.map(k, mesh);
            for v in &mapped.vertices {
                let (x, y) = (f64::from(v.uv[0]) * SKIN_SIZE as f64, f64::from(v.uv[1]) * SKIN_SIZE as f64);
                let inside = x >= r.x as f64 && x <= (r.x + r.w) as f64 && y >= r.y as f64 && y <= (r.y + r.h) as f64;
                assert!(inside, "{panel:?}: uv {:?} outside its rectangle {r:?}", v.uv);
            }
        }
        let numbers = [7];
        let t = skin_textures(&m, &numbers);
        assert_eq!((t.color.len(), t.orm.len(), t.normal.len()), (1, 1 + usize::from(crate::livery::WEAR_LAYER), 1), "the ORM layer and the wear masks after it");
        t.check().unwrap();
        let mapped: Vec<Mesh> = panels.iter().enumerate().map(|(k, (_, mesh))| layout.map(k, mesh)).collect();
        let parts: Vec<(usize, &Mesh)> = mapped.iter().enumerate().collect();
        let bake = skin::bake(&layout, &parts);
        let texel = |part: usize, p: Vec3| -> [u8; 4] {
            let r = layout.regions[part];
            let mut best = (f64::MAX, 0);
            for y in r.y..r.y + r.h {
                for x in r.x..r.x + r.w {
                    let k = y * SKIN_SIZE + x;
                    if usize::from(bake.part[k]) != part {
                        continue;
                    }
                    let q = bake.pos[k];
                    let d = (Vec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2])) - p).length();
                    if d < best.0 {
                        best = (d, k);
                    }
                }
            }
            assert!(best.0 < 0.01, "no texel of part {part} within a centimetre of {p:?} ({:.3} m)", best.0);
            t.color[0][best.1]
        };
        let livery = crate::livery::Livery::of(7);
        let srgb = |c: [f32; 3]| c.map(|v| (255.0 * v.ppowf(1.0 / 2.2)) as i32);
        let near = |got: [u8; 4], want: [f32; 3]| (0..3).all(|i| (i32::from(got[i]) - srgb(want)[i]).abs() < 25);
        let (nose, _) = loft_sections(&m.body, Finish::Nose).unwrap();
        let nose_top = Vec3::new(1.6, 0.0, loft_top(&nose, 1.6, 0.0));
        assert!(near(texel(0, nose_top), livery.stripe), "nose top {:?}", texel(0, nose_top));
        let s = section_at(&nose, 1.8);
        let nose_side = Vec3::new(1.8, s.half_width, 0.5 * (s.top + s.bottom));
        assert!(near(texel(0, nose_side), livery.body), "nose side {:?}", texel(0, nose_side));
        let left_pod = panels.iter().position(|(panel, mesh)| *panel == Panel::Sidepod && mesh.vertices[0].position[1] > 0.0).unwrap();
        let (pod, ..) = NumberPanel::Side(1.0).place(&m.body, 0.0, 0.085, 0.0);
        let rim = texel(left_pod, pod);
        assert!(rim.iter().take(3).all(|&c| c > 200), "roundel {rim:?}");
        let ink = (0..60)
            .map(|k| NumberPanel::Side(1.0).place(&m.body, -0.05 + 0.1 * f64::from(k) / 60.0, 0.0, 0.0).0)
            .filter(|&q| texel(left_pod, q).iter().take(3).all(|&c| c < 40))
            .count();
        assert!(ink > 2, "no digit across the roundel's middle");
        let tire = &m.tires[0];
        let front = panels.len() - 2;
        let rt = tire.rim_radius + 0.55 * (tire.outer_radius - tire.rim_radius);
        let side_y = 0.5 * 0.84 * tire.width + 0.01;
        let letters = (0..80)
            .map(|k| f64::from(k) / 80.0 * 0.16 - 0.08)
            .filter(|&a| texel(front, Vec3::new(-rt * a.psin(), side_y, rt * a.pcos())).iter().take(3).all(|&c| c > 120))
            .count();
        assert!(letters > 3, "no lettering round the top of the sidewall");
        let tread = texel(front, Vec3::new(0.0, 0.0, tire.outer_radius));
        let wall = texel(front, Vec3::new(0.0, side_y, tire.rim_radius + 0.02));
        assert!(tread[0] > wall[0] && tread[0] < 80, "tread {tread:?}, sidewall {wall:?}");
    }

    #[cfg(windows)]
    #[test]
    fn car_renders_on_the_gpu() {
        let _gpu = apex_platform::gpu_lock::for_test();
        use apex_platform::window::Window;
        use apex_render::{Camera, Overlay, RenderOptions, Scene};
        let mut window = match Window::new("apex car model test", 320, 200) {
            Ok(w) => w,
            Err(e) => return eprintln!("skipped: no window ({e})"),
        };
        let mut renderer = match Renderer::new(window.hwnd(), 320, 200, &RenderOptions { msaa_samples: 4, auto_exposure: false, ..RenderOptions::default() }) {
            Ok(r) => r,
            Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
        };
        window.pump();
        let model = model();
        let first = CarMeshes::new(&mut renderer, model.clone(), 1).unwrap();
        let ids = first.mesh_ids();
        let held = renderer.resources();
        assert_eq!(held.meshes, ids.len(), "mesh_ids lists every mesh the car uploaded");
        renderer.remove_meshes(&ids).unwrap();
        assert_eq!((renderer.resources().meshes, renderer.resources().mesh_bytes), (0, 0));
        let mut car = CarMeshes::new(&mut renderer, model.clone(), 1).unwrap();
        assert_eq!(renderer.resources(), held, "the same slots reused");
        let mut snap = Snapshot { position: Vec3::new(2500.0, -1800.0, 30.0 + model.cg_height), ..Default::default() };
        snap.wheels[0].steer = 0.3;
        snap.wheels[1].steer = 0.25;
        let mut meshes = Vec::new();
        car.instances(&snap, 1.0 / 240.0, &mut meshes);
        let height = 4.0;
        let camera = Camera {
            position: snap.position + Vec3::new(0.0, 0.0, height),
            orientation: Quat::from_axis_angle(Vec3::Y, FRAC_PI_2),
            vertical_fov: 0.9,
        };
        let overlay = Overlay::new();
        renderer.request_screenshot();
        let driver = car.pose_driver(&snap);
        renderer
            .render(&Scene { camera, boxes: &[], meshes: &meshes, skins: driver.as_slice(), paved_ground: true, screens: &[], overlay: &overlay, shadow_focus: None, effects: Default::default() })
            .unwrap();
        let shot = renderer.take_screenshot().unwrap().expect("no screenshot");
        let px = |x: f64, y: f64, z: f64| {
            let scale = 100.0 / (0.45f64.ptan() * (height + model.cg_height - z));
            let (u, v) = (160.0 - y * scale, 100.0 - x * scale);
            let i = ((v.round() as u32 * shot.width + u.round() as u32) * 4) as usize;
            [shot.rgba[i], shot.rgba[i + 1], shot.rgba[i + 2]]
        };
        let paint = px(1.2, 0.15, 0.42);
        assert!(paint[2] > paint[0] + 20 && paint[2] > paint[1], "paint {paint:?}");
        let stripe = px(1.2, 0.0, 0.43);
        assert!(stripe.iter().all(|&c| c > 120), "stripe {stripe:?}");
        let tire = px(model.axle_x[1], 0.5 * model.track[1], 2.0 * model.radius[1]);
        assert!(tire.iter().all(|&c| c < 70), "tire {tire:?}");
        let (hc, hr) = HELMET;
        let helmet = px(hc.x, 0.0, hc.z + hr);
        assert!(helmet[0] > 150 && i32::from(helmet[2]) < i32::from(helmet[0]) - 70, "helmet {helmet:?}");
    }

    fn inside_loft(rows: &[[f64; 5]], y0: f64, p: Vec3) -> bool {
        let mut rows = rows.to_vec();
        rows.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let lofted = sections(&rows);
        let s = section_at(&lofted, p.x);
        (lofted[0].x..=lofted[lofted.len() - 1].x).contains(&p.x) && p.z > s.bottom && p.z < s.top && (p.y - y0).abs() < loft_side(&lofted, p.x, p.z)
    }

    #[test]
    fn the_f4s_rear_dampers_lie_inside_its_engine_cover() {
        let d = CarDefinition::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data"), "cars/f4.toml").unwrap();
        let m = CarModel::new(&d).unwrap();
        let cover = m.body.first_loft(Finish::EngineCover).expect("an engine cover");
        for travel in [-0.04, 0.0, 0.04] {
            for corner in [2, 3] {
                let mut wheels = [WheelState::default(); 4];
                wheels[corner] = wheel(travel, 0.0, 0.0, 0.0);
                let parts = m.corner_parts(corner, &wheels);
                let dampers: Vec<&Link> = parts.links.iter().filter(|l| l.part == Part::Damper).collect();
                assert_eq!(dampers.len(), 1);
                let (a, b) = parts.spring;
                let r = dampers[0].radius;
                for k in 0..=10 {
                    let p = a + (b - a) * (f64::from(k) / 10.0);
                    for edge in [Vec3::new(0.0, r * p.y.signum(), 0.0), Vec3::new(0.0, 0.0, r), Vec3::new(0.0, 0.0, -r)] {
                        assert!(inside_loft(&cover.sections, cover.y, p + edge), "corner {corner}, travel {travel}: the damper at {p:?} outside the engine cover");
                    }
                }
            }
        }
    }
}
