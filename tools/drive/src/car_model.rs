//! The car as the renderer draws it: a procedural Formula Ford 1600-class
//! single-seater built from the car file. Original design; each car's
//! colours (body, centre stripe, helmet), race number and (invented)
//! sponsors come from its [`Livery`] (`livery.rs`, APE-25), printed into
//! the paint's texture with the panels' seams and fasteners and the tires'
//! lettering (APE-183): the bodywork and tires carry texture coordinates
//! into one atlas ([`Panel`], [`skin_layout`], `skin.rs`), shaded with
//! glTF's metallic-roughness images (`apex_render::MeshTextures`). No real
//! logos.
//!
//! Sizes come from the car definition: axle positions (wheelbase and CG),
//! tracks, tire sizes (and the 13 in rims their sizes give), the loaded
//! radius at static load (wheel centre height at ride height), the
//! wishbones from the suspension linkage (`apex_vehicle::suspension`), the
//! caster. The bodywork's own shape (nose, tub, sidepods, engine cover) is
//! drawn to fit inside those.
//!
//! Everything is built once in a *ground frame*: body axes (x forward, y
//! left, z up) with the origin on the ground under the CG at design ride
//! height. Each frame [`CarMeshes::instances`] poses the parts from a
//! [`Snapshot`]: the body with the car, each wheel from its travel, camber,
//! steer and spin, and the suspension links between body pivots and the
//! moving uprights, so they follow the travel. Rendering only: nothing here
//! feeds back into physics.
//!
//! A wheel turning fast enough for its spokes to strobe (more than
//! [`BLUR_FROM`] in a frame) draws them as a blur instead: a disc in their
//! plane, as opaque as the spokes cover it over the frame
//! (`apex_render::Detail::Spokes`). The mirrors' glass shows what the
//! renderer draws from the camera's reflection in it ([`CarMeshes::mirrors`]).
//!
//! Materials (`apex_render::Material`, physically based): lacquered paint
//! over the bodywork and helmet, a carbon-fibre seat (woven, under a
//! clearcoat), painted steel for the roll hoop and frame, cast metal for
//! the gearbox, steel brushed along each link for the uprights and
//! wishbones (`apex_render::Detail::Brushed`), chromed damper rods,
//! rubber tires with a scrubbed tread, alloy rims and iron brake discs
//! turned round the axle (`apex_render::Detail::Turned`), a smoked visor
//! and silvered mirror glass. The driver's arms and gloves hold the steering
//! wheel (`arms.rs`).
//!
//! Further away the car is drawn in fewer, coarser pieces ([`Lod`]): from
//! about 15 m the body in two (painted and the rest, the suspension, the
//! arms and the steering wheel fixed straight ahead at ride height in it)
//! and four whole wheels, still steered and turning, 6 draws instead of
//! ~140; from about 60 m one piece, 1 draw. Each level draws its
//! paintwork apart, textured in the car's livery (mid: 2 more draws, the
//! paint and the helmet; far: 1 more). The
//! distances scale with the view's pixels per radian, so the narrower
//! frusta of triple screens keep detail further out.

use crate::livery::{Livery, paint_material, tire_material};
use crate::skin::{self, Layout};
use crate::visual::{MirrorFace, Piece, Shading, VisualModel};
use crate::scene::{Snapshot, WheelState};
use apex_core::math::{Mat3, Quat, Transform, Vec3};
use apex_render::mesh::{LoftSection, TireShape, cuboid, lathe, lathe_uv, loft, loft_uv, sphere, superellipse, tube, z_to};
use apex_render::{GrainAxis, Material, Mesh, MeshId, MeshInstance, MeshPacker, MeshTextures, MeshVertex, Mirror, PackedMeshes, Renderer, TextureLayers, UploadedMeshTextures};
use apex_vehicle::CarDefinition;
use apex_vehicle::suspension::{CornerKinematics, LinkagePoints};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Bead seat radius of the class's 13 in rims (the tire files' sizes,
/// 6.0/21.0-13 and 7.0/22.0-13) [m].
pub const RIM_RADIUS: f64 = 0.5 * 13.0 * 0.0254;
/// The rim's spokes: how many, half their width [m], from the hub's
/// radius out [m].
const SPOKES: u32 = 5;
const SPOKE_HALF_WIDTH: f64 = 0.019;
const SPOKE_FROM: f64 = 0.045;
/// Angle a wheel turns in a frame [rad] beyond which its spokes are drawn
/// as a blur: at 240 Hz about 8 m/s (they no longer look still, and soon
/// strobe).
pub const BLUR_FROM: f64 = 0.12;
/// Each mirror's glass: the centre of its face (the left one; the right
/// mirrors it in y), ground frame [m], and half its silvered area [m].
const MIRROR_FACE: Vec3 = Vec3::new(0.1915, 0.45, 0.61);
const MIRROR_HALF: (f64, f64) = (0.039, 0.019);
/// Where each mirror is aimed: back along the car, a little out and down,
/// as a driver sets them (the left one; ground frame).
const MIRROR_AIM: Vec3 = Vec3::new(-1.0, 0.06, -0.02);

/// Section width over the tread width (the sidewalls bulge past it).
const SECTION_OVER_TREAD: f64 = 1.09;

/// Where the driver's helmet sits (ground frame) and its radius. The
/// cockpit camera (`CarShape::cockpit_camera`, x -0.35, 0.85 m up) is
/// inside it; its faces all turn away from the eye there and are culled.
pub const HELMET: (Vec3, f64) = (Vec3::new(-0.40, 0.0, 0.84), 0.125);

/// Top of the roll hoop (ground frame): 2.5 cm of tube above the helmet's
/// top would fail scrutineering, so it clears it by more than 5 cm.
const HOOP_TOP: f64 = 1.02;

// ---------------------------------------------------------------- livery

const PAINT: Material = Material::paint([0.02, 0.11, 0.42], 0.35);
const DARK: Material = Material::glossy([0.025, 0.025, 0.028], 0.75);
const FRAME: Material = Material::metal([0.55, 0.56, 0.58], 0.35);
const CASTING: Material = Material::metal([0.42, 0.42, 0.40], 0.55);
const EXHAUST: Material = Material::metal([0.50, 0.42, 0.34], 0.45);
const HELMET_PAINT: Material = Material::paint([0.85, 0.62, 0.05], 0.3);
/// Smoked visor: a dark, smooth dielectric (its reflection is all that
/// shows from outside).
const VISOR: Material = Material::glossy([0.012, 0.012, 0.015], 0.04);
const SUIT: Material = Material::glossy([0.10, 0.10, 0.12], 0.85);
/// The forearms' sleeves and the gloves: their colours are the vertex
/// colours (`arms::SLEEVE_COLOR`, `arms::GLOVE_COLOR`).
const SLEEVE_AND_GLOVE: Material = Material::glossy([1.0; 3], 0.8);
/// The seat's shell: carbon fibre, lacquered.
const SEAT: Material = Material::carbon([0.045, 0.045, 0.05], 0.4);
/// The rain light on its post behind the gearbox: a dark red lens, lit
/// red in the wet ([`CarMeshes::set_rain_light`]), several times as bright
/// as a sunlit white card so it shows through the spray.
const LAMP: Material = Material::glossy([0.30, 0.01, 0.01], 0.2);
const LAMP_LIT: Material = Material::emissive([3.0, 0.06, 0.02]);
const GLASS: Material = Material::metal([0.10, 0.10, 0.11], 0.3);
const RUBBER: Material = Material::glossy([0.03, 0.03, 0.032], 0.75);
/// The tread's scrubbed rubber is a little lighter than the sidewalls (a
/// vertex colour over [`RUBBER`]).
const TREAD: [f32; 3] = [1.35, 1.35, 1.32];
const ALLOY: Material = Material::metal([0.62, 0.63, 0.66], 0.3);
/// The rim's barrel and hub: the same alloy turned on a lathe, in rings
/// round the wheel's axis (its y). The spokes stay plain: their blur is
/// [`ALLOY`] too, so they do not change as they start to blur.
const RIM: Material = Material::turned([0.62, 0.63, 0.66], 0.3).grain_about(GrainAxis::Y);
/// Wishbones, rockers and uprights: steel, brushed along each link (the
/// unit tube's z).
const ARM: Material = Material::brushed([0.60, 0.60, 0.62], 0.3);
/// Their ball joints and pivots.
const JOINT: Material = Material::metal([0.60, 0.60, 0.62], 0.3);
const SPRING: Material = Material::glossy([0.85, 0.55, 0.03], 0.3);
const DAMPER: Material = Material::glossy([0.06, 0.06, 0.07], 0.35);
const ROD: Material = Material::metal([0.85, 0.85, 0.88], 0.15);
/// Cast iron, its faces ground in rings round the axle (the disc's link,
/// a unit tube along it, turns round its z).
const DISC: Material = Material::turned([0.30, 0.30, 0.31], 0.5);

// ------------------------------------------------------------- dimensions

/// The car's dimensions and suspension, from its definition.
#[derive(Debug, Clone)]
pub struct CarModel {
    /// Front and rear axle positions ahead of the CG [m] (rear negative).
    pub axle_x: [f64; 2],
    /// Front and rear track [m].
    pub track: [f64; 2],
    pub cg_height: f64,
    /// Front and rear tires as drawn.
    pub tires: [TireShape; 2],
    /// Loaded radius at static load: wheel centre height at ride height [m].
    pub radius: [f64; 2],
    /// FL, FR, RL, RR.
    kinematics: [CornerKinematics; 4],
    /// Caster angle [rad] (top of the steering axis rearward).
    caster: f64,
    /// The glTF model the car file names (`[visual] model`, `visual.rs`),
    /// read when the car's meshes are made.
    pub visual: Option<std::path::PathBuf>,
}

/// +1 on the left (FL, RL), -1 on the right.
fn side(corner: usize) -> f64 {
    if corner.is_multiple_of(2) { 1.0 } else { -1.0 }
}

impl CarModel {
    pub fn new(def: &CarDefinition) -> Self {
        let p = &def.params;
        let wb = p.geometry.wheelbase;
        let tire = |t: &apex_tire::Tire| {
            let tread = if t.structure.tread_width > 0.0 { t.structure.tread_width } else { 0.16 };
            TireShape { outer_radius: t.mf.unloaded_radius, rim_radius: RIM_RADIUS, width: SECTION_OVER_TREAD * tread }
        };
        let kin = |front: bool, left: bool| def.axle_geometry(front).corner(front, left);
        Self {
            axle_x: [wb * (1.0 - p.mass.weight_front), -wb * p.mass.weight_front],
            track: [p.geometry.track_front, p.geometry.track_rear],
            cg_height: p.mass.cg_height,
            tires: [tire(&def.front_tire), tire(&def.rear_tire)],
            radius: [
                def.front_tire.loaded_radius(def.static_load(true)),
                def.rear_tire.loaded_radius(def.static_load(false)),
            ],
            kinematics: [kin(true, true), kin(true, false), kin(false, true), kin(false, false)],
            caster: p.steering.caster_deg.to_radians(),
            visual: def.visual_model.clone(),
        }
    }

    /// Design contact patch of a corner, ground frame.
    pub fn design_patch(&self, corner: usize) -> Vec3 {
        let a = corner / 2;
        Vec3::new(self.axle_x[a], side(corner) * 0.5 * self.track[a], 0.0)
    }

    /// The front-view linkage at `travel` (see [`LinkagePoints`]). The
    /// linear model has no hardpoints: then a stand-in of the same shape
    /// (arms that stretch a little) so the car still draws.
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

    /// The wheel's pose in the ground frame: centred on its hub, the tire's
    /// spin axis along its y. It rides on the travel (the contact patch
    /// moves as the kinematics say), leans by the camber, turns by the steer
    /// (fronts about the steering axis, so the patch scrubs round) and spins
    /// by the spin angle. Right-hand wheels are turned half round so the
    /// rim's face looks outboard.
    pub fn wheel_pose(&self, corner: usize, w: &WheelState) -> Transform {
        let (centre, upright) = self.hub(corner, w);
        let flip = if side(corner) > 0.0 { Quat::IDENTITY } else { Quat::from_axis_angle(Vec3::Z, PI) };
        Transform::new(centre, upright * Quat::from_axis_angle(Vec3::Y, w.spin) * flip)
    }

    /// Wheel centre and the upright's orientation (steered and cambered,
    /// not spun), ground frame.
    fn hub(&self, corner: usize, w: &WheelState) -> (Vec3, Quat) {
        let r = self.radius[corner / 2];
        let pose = self.kinematics[corner].pose(w.travel);
        let patch = self.design_patch(corner) + pose.contact;
        let centre = patch + Vec3::new(0.0, w.camber.sin(), w.camber.cos()) * r;
        let steer = Quat::from_axis_angle(Vec3::Z, w.steer);
        let pivot = if corner < 2 { self.kingpin_at(corner, w.travel, centre.z) } else { centre };
        let centre = pivot + steer.rotate(centre - pivot);
        (centre, steer * Quat::from_axis_angle(Vec3::X, -w.camber))
    }

    /// Lower and upper ball joints at `travel`, ground frame. The upper one
    /// sits back by the caster at the front.
    fn ball_joints(&self, corner: usize, travel: f64) -> (Vec3, Vec3) {
        let lp = self.linkage(corner, travel);
        let d = self.design_patch(corner);
        let x = d.x + self.kinematics[corner].pose(travel).contact.x;
        let lbj = Vec3::new(x, d.y + lp.lower_ball_joint.0, lp.lower_ball_joint.1);
        let mut ubj = Vec3::new(x, d.y + lp.upper_ball_joint.0, lp.upper_ball_joint.1);
        if corner < 2 {
            ubj.x -= (ubj.z - lbj.z) * self.caster.tan();
        }
        (lbj, ubj)
    }

    /// The point at height `z` on the line through the ball joints (the
    /// steering axis at the front).
    fn kingpin_at(&self, corner: usize, travel: f64, z: f64) -> Vec3 {
        let (l, u) = self.ball_joints(corner, travel);
        l + (u - l) * ((z - l.z) / (u.z - l.z))
    }

    /// The suspension of one corner, ground frame: wishbones, upright, the
    /// spring and damper (front: pushrod and rocker; rear: outboard
    /// coil-over), the track rod or half-shaft. `wheels` are all four (the
    /// rack moves with both fronts).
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
        let mut links = Vec::with_capacity(20);
        let mut joints = Vec::with_capacity(8);
        let mut link = |a: Vec3, b: Vec3, radius: f64, part: Part| links.push(Link { a, b, radius, part });

        // Wishbones: two legs each from the ball joint to pivots on the
        // chassis, which brackets tie into the frame inside the bodywork.
        for (bj, inner, spread) in [(lbj, lower_in, spread_lower), (ubj, upper_in, spread_upper)] {
            for dx in [-spread, spread] {
                let pivot = inner + Vec3::new(dx, 0.0, 0.0);
                link(bj, pivot, 0.011, Part::Arm);
                link(pivot, Vec3::new(pivot.x, s * 0.10, pivot.z), 0.014, Part::Frame);
                joints.push((pivot, 0.018));
            }
            joints.push((bj, 0.026));
        }
        // Upright between the ball joints, hub out to the wheel centre.
        let (centre, upright) = self.hub(corner, w);
        let axis = self.kingpin_at(corner, w.travel, centre.z);
        link(lbj, ubj, 0.022, Part::Upright);
        link(axis, centre, 0.03, Part::Upright);
        // Brake disc inboard of the hub (steers, does not need to spin).
        let out = upright.rotate(Vec3::Y) * s;
        let disc = centre - out * 0.06;
        link(disc, disc + out * DISC_THICKNESS, DISC_RADIUS, Part::Disc);

        // Pushrod or coil-over lower end, on the lower wishbone just inboard
        // of the ball joint: it rises and falls with the travel.
        let mount = lbj + (lower_in - lbj) * 0.12 + Vec3::new(0.0, 0.0, 0.015);
        let spring = if front {
            // Rocker on the chassis top, turned by the pushrod (constant
            // length); its other arm works a damper running back inside the
            // nose.
            let k = (s * 0.17, 0.36);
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
            // The damper stands in the nose along the way that arm moves
            // at ride height (down and inboard), so the rocker works it.
            let b_rest = add2(k, scale2(rot2(unit2(sub2(a0, k)), s * FRAC_PI_2), rb));
            let along = rot2(unit2(sub2(b_rest, k)), s * FRAC_PI_2);
            let along = if along.1 > 0.0 { scale2(along, -1.0) } else { along };
            let foot = add2(b_rest, scale2(along, 0.20));
            let top = Vec3::new(ax - 0.04, foot.0, foot.1);
            link(b3, top, 0.006, Part::Rod);
            link(b3 + (top - b3) * 0.45, top, 0.02, Part::Damper);

            // Steering: arm ahead of the axis, track rod in to the rack,
            // which slides with the mean steer of the two fronts.
            let z = 0.19;
            let arm_end = self.kingpin_at(corner, w.travel, z) + Quat::from_axis_angle(Vec3::Z, w.steer).rotate(Vec3::new(0.11, -s * 0.02, 0.0));
            let shift = 0.11 * 0.5 * (wheels[0].steer.sin() + wheels[1].steer.sin());
            link(self.kingpin_at(corner, w.travel, z), arm_end, 0.012, Part::Upright);
            link(arm_end, Vec3::new(ax + 0.11, s * 0.20 + shift, z), 0.009, Part::Rod);
            (b3, top)
        } else {
            // Outboard coil-over between the wishbone legs to a frame
            // cross-tube; half-shaft from the gearbox to the hub.
            let top = Vec3::new(ax, s * 0.42, 0.47);
            link(mount, top, 0.007, Part::Rod);
            link(mount + (top - mount) * 0.45, top, 0.022, Part::Damper);
            link(top, Vec3::new(ax, s * 0.12, 0.47), 0.016, Part::Frame);
            joints.push((top, 0.02));
            let inboard = Vec3::new(ax, s * 0.11, self.radius[a]);
            link(inboard, centre, 0.016, Part::Shaft);
            joints.push((inboard, 0.035));
            joints.push((centre - out * 0.075, 0.035));
            // Toe link behind the axle, upright to chassis.
            link(lbj + Vec3::new(-0.10, 0.0, 0.04), lower_in + Vec3::new(-0.20, 0.0, 0.04), 0.009, Part::Arm);
            (mount, top)
        };
        CornerParts { links, joints, spring }
    }

    /// Spring length at ride height (between the perches), front or rear.
    fn spring_length(&self, axle: usize) -> f64 {
        let (a, b) = self.corner_parts(2 * axle, &[WheelState::default(); 4]).spring;
        SPRING_SPAN * (b - a).length()
    }
}

/// The spring runs over this share of its damper's length, at the top.
const SPRING_SPAN: f64 = 0.6;

/// What a suspension link is, for its material.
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

/// A round link from `a` to `b`, ground frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Link {
    pub a: Vec3,
    pub b: Vec3,
    pub radius: f64,
    pub part: Part,
}

/// One corner's suspension, ground frame.
#[derive(Debug, Clone, PartialEq)]
pub struct CornerParts {
    pub links: Vec<Link>,
    /// Ball joints, pivots and CV joints: centre and radius.
    pub joints: Vec<(Vec3, f64)>,
    /// The damper's ends (lower, upper); the spring sits on its top part.
    pub spring: (Vec3, Vec3),
}

// --------------------------------------------------------------- 2D help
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
    a.0.hypot(a.1)
}
fn unit2(a: V2) -> V2 {
    scale2(a, 1.0 / len2(a).max(1e-12))
}
/// Rotated counter-clockwise (y towards z) by `angle`.
fn rot2(a: V2, angle: f64) -> V2 {
    let (s, c) = angle.sin_cos();
    (a.0 * c - a.1 * s, a.0 * s + a.1 * c)
}
/// Where two circles cross; None if they do not.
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

// ----------------------------------------------------------------- meshes

/// One loft section of the bodywork: at `x`, `half_width` across, from
/// `bottom` to `top` above the ground, a superellipse of `exponent`.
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

/// How finely the curved parts are built: points round each body
/// section, segments round a tire, a rim's barrel and its hub, a ball, a
/// tube, a cast cylinder and the helmet; every `profile`-th point of the
/// tire's cross-section. And what a coarser level leaves out: the
/// suspension's ball joints, the whole suspension, the spokes.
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
    profile: usize,
    joints: bool,
    suspension: bool,
    spokes: bool,
}

/// The brake disc: radius and thickness [m]. It has its own round mesh
/// ([`disc_mesh`]), not the shared tube's few sides scaled up to it.
const DISC_RADIUS: f64 = 0.115;
const DISC_THICKNESS: f64 = 0.014;

/// A brake disc along +z from the origin, `segments` round.
fn disc_mesh(segments: usize) -> Mesh {
    tube(Vec3::ZERO, Vec3::new(0.0, 0.0, DISC_THICKNESS), DISC_RADIUS, segments)
}

/// The car up close, and its coarser levels of detail ([`Lod`]).
const FULL: Segments = Segments {
    outline: 40,
    tire: 64,
    rim: 48,
    // Its turned highlight shows a coarser hub's facets in a close-up.
    hub: 32,
    ball: 14,
    tube: 14,
    // Seen side-on through the blurred spokes, a coarse disc is a polygon.
    disc: 48,
    cylinder: 28,
    helmet: 32,
    profile: 1,
    joints: true,
    suspension: true,
    spokes: true,
};
const MID: Segments = Segments {
    outline: 16,
    tire: 16,
    rim: 12,
    hub: 8,
    ball: 6,
    tube: 4,
    disc: 16,
    cylinder: 10,
    helmet: 12,
    profile: 2,
    joints: false,
    ..FULL
};
/// From 60 m a wishbone and a spoke are under half a pixel thick.
const FAR: Segments = Segments {
    outline: 8,
    tire: 10,
    rim: 8,
    hub: 6,
    ball: 4,
    tube: 4,
    disc: 8,
    cylinder: 6,
    helmet: 6,
    profile: 4,
    joints: false,
    suspension: false,
    spokes: false,
};

/// A loft through `sections` at `y`, `outline` points round each. Each
/// outline starts at its bottom, so the texture's seam (`mesh::loft`) is
/// underneath and v runs round the section from its top (0) down each
/// side: - on the left, + on the right.
fn body_loft(sections: &[Section], y: f64, outline: usize) -> Mesh {
    let s: Vec<LoftSection> = sections
        .iter()
        .map(|s| {
            let mut points = superellipse(s.half_width, 0.5 * (s.top - s.bottom), s.exponent, outline);
            // The superellipse starts on the left (+y); a quarter turn
            // back is its bottom.
            points.rotate_left(3 * outline / 4);
            LoftSection { center: Vec3::new(s.x, y, 0.5 * (s.bottom + s.top)), outline: points }
        })
        .collect();
    loft_uv(&s, true)
}

/// Round solid along x from `x0` to `x1` (radius `r0` to `r1`) at (y, z).
fn x_cylinder(x0: f64, x1: f64, r0: f64, r1: f64, y: f64, z: f64, segments: usize) -> Mesh {
    let len = (x1 - x0).abs();
    let dir = if x1 > x0 { Vec3::X } else { -Vec3::X };
    lathe(&[[0.0, 0.0], [r0, 0.0], [r1, len], [0.0, len]], segments, false).transformed(z_to(dir), Vec3::new(x0, y, z))
}

/// A bent tube through `points`, balls at the bends, `segments` round.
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

/// Nose cone and the tub ahead of the cockpit, back to the dash bulkhead.
const NOSE: [Section; 10] = [
    sec(0.22, 0.30, 0.035, 0.60, 3.2),
    sec(0.45, 0.295, 0.035, 0.585, 3.2),
    sec(0.75, 0.28, 0.04, 0.52, 3.0),
    sec(1.05, 0.27, 0.045, 0.45, 2.9),
    sec(1.35, 0.255, 0.05, 0.40, 2.8),
    sec(1.60, 0.23, 0.06, 0.35, 2.7),
    sec(1.80, 0.19, 0.07, 0.31, 2.6),
    sec(1.95, 0.14, 0.085, 0.275, 2.5),
    sec(2.05, 0.095, 0.10, 0.25, 2.4),
    sec(2.12, 0.05, 0.12, 0.225, 2.2),
];

/// Front of the cockpit opening: the scuttle, where the nose starts [m].
#[cfg(test)]
pub const SCUTTLE_X: f64 = NOSE[0].x;

/// Height of the nose's top on the centreline at `x` (between its
/// sections), with the stripe on it [m]: what the driver looks over.
#[cfg(test)]
pub fn nose_top(x: f64) -> f64 {
    let i = NOSE.windows(2).position(|w| x <= w[1].x).unwrap_or(NOSE.len() - 2);
    let (a, b) = (NOSE[i], NOSE[i + 1]);
    let t = ((x - a.x) / (b.x - a.x)).clamp(0.0, 1.0);
    a.top + (b.top - a.top) * t + 0.008
}

/// A loft's section at `x`, between its sections (clamped to its ends).
fn section_at(sections: &[Section], x: f64) -> Section {
    let i = sections.windows(2).position(|w| x <= w[1].x).unwrap_or(sections.len() - 2);
    let (a, b) = (sections[i], sections[i + 1]);
    let t = ((x - a.x) / (b.x - a.x)).clamp(0.0, 1.0);
    let mix = |p: f64, q: f64| p + (q - p) * t;
    sec(mix(a.x, b.x), mix(a.half_width, b.half_width), mix(a.bottom, b.bottom), mix(a.top, b.top), mix(a.exponent, b.exponent))
}

/// Height of a loft's top at `x`, `y` across from its middle [m].
fn loft_top(sections: &[Section], x: f64, y: f64) -> f64 {
    let s = section_at(sections, x);
    let (a, b) = (s.half_width, 0.5 * (s.top - s.bottom));
    let t = (y.abs() / a).min(1.0);
    0.5 * (s.top + s.bottom) + b * (1.0 - t.powf(s.exponent)).max(0.0).powf(1.0 / s.exponent)
}

/// Height of the instrument cowl's top at `x`, `y` [m]: what the wind
/// deflector stands on (`cockpit.rs`).
pub fn cowl_top(x: f64, y: f64) -> f64 {
    loft_top(&COWL, x, y)
}

/// How far a loft's side stands out from its middle at `x`, `z` above
/// the ground [m].
#[cfg(test)]
fn loft_side(sections: &[Section], x: f64, z: f64) -> f64 {
    let s = section_at(sections, x);
    let (a, b) = (s.half_width, 0.5 * (s.top - s.bottom));
    let t = ((z - 0.5 * (s.top + s.bottom)).abs() / b).min(1.0);
    a * (1.0 - t.powf(s.exponent)).max(0.0).powf(1.0 / s.exponent)
}

/// Where the race numbers go (`livery.rs`): on top of the nose, read from
/// in front of the car, and on the outside of each sidepod, read from
/// that side.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum NumberPanel {
    Nose,
    /// +1 the left sidepod, -1 the right.
    Side(f64),
}

/// The nose's number centre [m along x], and the sidepods' (x, z).
const NOSE_NUMBER_X: f64 = 1.0;
const SIDE_NUMBER: (f64, f64) = (-0.36, 0.205);

impl NumberPanel {
    pub const ALL: [NumberPanel; 3] = [Self::Nose, Self::Side(1.0), Self::Side(-1.0)];

    /// The paint under the panel's point (`u` right, `v` up as its viewer
    /// sees it, from its centre [m]), ground frame.
    #[cfg(test)]
    fn surface(self, u: f64, v: f64) -> Vec3 {
        match self {
            Self::Nose => {
                let (x, y) = (NOSE_NUMBER_X - v, u);
                Vec3::new(x, y, loft_top(&NOSE, x, y))
            }
            Self::Side(side) => {
                let (x, z) = (SIDE_NUMBER.0 - side * u, SIDE_NUMBER.1 + v);
                Vec3::new(x, side * (SIDEPOD_Y + loft_side(&SIDEPOD, x, z)), z)
            }
        }
    }

    /// The point `lift` [m] off the paint at (`u`, `v`), and the paint's
    /// outward normal there, ground frame.
    #[cfg(test)]
    pub fn place(self, u: f64, v: f64, lift: f64) -> (Vec3, Vec3) {
        let e = 1e-3;
        let du = self.surface(u + e, v) - self.surface(u - e, v);
        let dv = self.surface(u, v + e) - self.surface(u, v - e);
        let n = du.cross(dv).try_normalize().unwrap_or(Vec3::Z);
        (self.surface(u, v) + n * lift, n)
    }

    /// Whether the panel lies on `panel` (the nose's on the nose, the
    /// sides' on the sidepods).
    pub fn on(self, panel: Panel) -> bool {
        matches!((self, panel), (Self::Nose, Panel::Nose) | (Self::Side(_), Panel::Sidepod))
    }

    /// The panel's (u right, v up) [m] at the paint's point `p` (ground
    /// frame) whose outward normal is `n`; None where the paint faces
    /// away from the panel's reader. The inverse of [`Self::surface`],
    /// projected along the reader's line of sight.
    pub fn project(self, p: [f64; 3], n: [f64; 3]) -> Option<[f64; 2]> {
        match self {
            Self::Nose => (n[2] > 0.5).then(|| [p[1], NOSE_NUMBER_X - p[0]]),
            Self::Side(side) => (n[1] * side > 0.5).then(|| [-side * (p[0] - SIDE_NUMBER.0), p[2] - SIDE_NUMBER.1]),
        }
    }
}

/// The car's painted parts, each a region of its texture atlas
/// (`skin.rs`, APE-183) with coordinates in metres over its surface: the
/// bodywork's lofts (along the spine, round the section from its top),
/// the small painted bits that take the plain body colour, and the tires
/// (round, along the profile).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Panel {
    Nose,
    Tub,
    EngineCover,
    Cowl,
    CockpitSide,
    Sidepod,
    /// Mirror stalks and pods: the body colour alone.
    Plain,
    /// The front (0) or rear (1) tire.
    Tire(usize),
}

impl Panel {
    /// How many times the atlas's density the part is mapped at: the
    /// tires finer, so their lettering reads from the cockpit.
    pub fn texel_scale(self) -> f64 {
        match self {
            Panel::Tire(_) => TIRE_TEXEL_SCALE,
            _ => 1.0,
        }
    }
}

/// See [`Panel::texel_scale`].
const TIRE_TEXEL_SCALE: f64 = 1.5;
/// The car's atlas: texels across, and the most texels per metre of the
/// bodywork (the layout takes less if the parts do not fit).
pub const SKIN_SIZE: usize = 2048;
const SKIN_DENSITY: f64 = 512.0;
/// The plain region's size [m]: a patch of body colour.
const PLAIN_PATCH: f64 = 0.02;

/// Behind the driver: the seat-back bulkhead, the hump over the engine and
/// its carburettor, tapering down over the bellhousing.
const ENGINE_COVER: [Section; 6] = [
    sec(-1.25, 0.15, 0.17, 0.42, 2.6),
    sec(-1.10, 0.20, 0.12, 0.52, 2.8),
    sec(-0.90, 0.24, 0.08, 0.64, 3.0),
    sec(-0.72, 0.27, 0.06, 0.70, 3.2),
    sec(-0.62, 0.29, 0.05, 0.68, 3.4),
    sec(-0.55, 0.30, 0.05, 0.64, 3.4),
];

/// Cockpit floor and lower sides, between the bulkheads.
const TUB: [Section; 2] = [sec(-0.60, 0.31, 0.035, 0.33, 4.0), sec(0.25, 0.31, 0.035, 0.33, 4.0)];

/// Instrument cowl over the dash (`cockpit.rs`, a panel at x 0.40),
/// faired into the nose.
const COWL: [Section; 3] = [sec(0.405, 0.15, 0.45, 0.745, 3.0), sec(0.55, 0.145, 0.45, 0.70, 3.0), sec(0.78, 0.11, 0.42, 0.53, 2.8)];

/// The driver's torso and shoulders in the seat, below the helmet.
const DRIVER: [Section; 4] = [
    sec(-0.56, 0.17, 0.36, 0.66, 2.6),
    sec(-0.48, 0.21, 0.36, 0.72, 3.0),
    sec(-0.38, 0.20, 0.36, 0.70, 3.0),
    sec(-0.28, 0.16, 0.36, 0.60, 2.6),
];

/// Cockpit side walls (one each side, at +-y).
const COCKPIT_SIDE: [Section; 4] =
    [sec(-0.60, 0.04, 0.28, 0.55, 3.0), sec(-0.40, 0.04, 0.28, 0.56, 3.0), sec(0.0, 0.04, 0.28, 0.57, 3.0), sec(0.25, 0.04, 0.28, 0.58, 3.0)];
const COCKPIT_SIDE_Y: f64 = 0.275;

/// Radiator sidepods (one each side): inlet at the front, tapering tail.
const SIDEPOD: [Section; 5] = [
    sec(-0.85, 0.07, 0.08, 0.26, 2.6),
    sec(-0.60, 0.11, 0.05, 0.34, 3.0),
    sec(-0.20, 0.12, 0.04, 0.37, 3.2),
    sec(0.00, 0.115, 0.045, 0.35, 3.2),
    sec(0.06, 0.10, 0.06, 0.31, 3.0),
];
const SIDEPOD_Y: f64 = 0.41;

/// The car's meshes, built once.
pub struct Parts {
    /// Bodywork in the body colour.
    pub paint: Mesh,
    /// Seat, radiator inlets.
    pub dark: Mesh,
    /// Roll hoop and its stays.
    pub frame: Mesh,
    /// Bellhousing and gearbox.
    pub casting: Mesh,
    pub exhaust: Mesh,
    pub helmet: Mesh,
    /// The helmet's visor: a shell over its front, round the eye.
    pub visor: Mesh,
    /// The driver's race suit.
    pub suit: Mesh,
    pub lamp: Mesh,
    pub glass: Mesh,
    /// The seat's shell, uv for the carbon's weave.
    pub seat: Mesh,
    /// Front and rear: tire and rim, about the y axis, rim face to +y.
    pub tires: [Mesh; 2],
    pub rims: [Mesh; 2],
    /// Front and rear: the rim's spokes, and their blur (a flat ring, not
    /// closed).
    pub spokes: [Mesh; 2],
    pub spoke_discs: [Mesh; 2],
    /// The mirrors' silvered faces, left and right (flat, not closed).
    pub mirrors: [Mesh; 2],
    /// Unit tube (radius 1, 0 to +z) and unit ball for the links.
    pub tube: Mesh,
    pub ball: Mesh,
    /// Front and rear springs: a helix up +z, its rest length long.
    pub springs: [Mesh; 2],
}

impl Parts {
    /// Every part, named, for checks.
    #[cfg(test)]
    pub fn all(&self) -> Vec<(&'static str, &Mesh)> {
        vec![
            ("paint", &self.paint),
            ("dark", &self.dark),
            ("frame", &self.frame),
            ("casting", &self.casting),
            ("exhaust", &self.exhaust),
            ("helmet", &self.helmet),
            ("visor", &self.visor),
            ("suit", &self.suit),
            ("lamp", &self.lamp),
            ("glass", &self.glass),
            ("seat", &self.seat),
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

    /// The bodywork that rides with the body (not wheels or links).
    pub fn body(&self) -> [&Mesh; 11] {
        [
            &self.paint,
            &self.dark,
            &self.frame,
            &self.casting,
            &self.exhaust,
            &self.helmet,
            &self.visor,
            &self.suit,
            &self.lamp,
            &self.glass,
            &self.seat,
        ]
    }
}

/// What each of [`Parts::body`] is drawn with.
const BODY_MATERIALS: [Material; 11] = [PAINT, DARK, FRAME, CASTING, EXHAUST, HELMET_PAINT, VISOR, SUIT, LAMP, GLASS, SEAT];

/// The visor's shell: an ellipsoid round the eye, centred a little ahead of
/// and above the helmet's centre, its half sizes along x, y and z [m]. It
/// stands proud of the helmet across the front only.
const VISOR_CENTRE: Vec3 = Vec3::new(-0.392, 0.0, 0.862);
const VISOR_HALF: Vec3 = Vec3::new(0.128, 0.110, 0.05);

/// A tire built as finely as `seg` says, its tread a little lighter than
/// its sidewalls (vertex colours, [`TREAD`]).
fn tire_mesh(tire: &TireShape, seg: Segments) -> Mesh {
    let mut m = tire_shape(tire, seg);
    for v in &mut m.vertices {
        // The tread faces out from the axle (y in the mesh), the sidewalls
        // along it.
        if v.normal[1].abs() < 0.4 {
            v.color = TREAD;
        }
    }
    m
}

/// A tire's shape built as finely as `seg` says: its cross-section thinned
/// to every `seg.profile`-th point (the bead and the tread's edges kept).
fn tire_shape(tire: &TireShape, seg: Segments) -> Mesh {
    if seg.profile <= 1 {
        return lathe_uv(&tire.profile(), seg.tire, true).transformed(Quat::from_axis_angle(Vec3::X, -FRAC_PI_2), Vec3::ZERO);
    }
    // The profile is a half (bead out to the tread) and its mirror back.
    let p = tire.profile();
    let half = p.len() / 2;
    let keep: Vec<usize> = (0..half).filter(|&i| i % seg.profile == 0 || i == half - 1).collect();
    let thin: Vec<[f64; 2]> = keep.iter().map(|&i| p[i]).chain(keep.iter().rev().map(|&i| p[p.len() - 1 - i])).collect();
    lathe_uv(&thin, seg.tire, true).transformed(Quat::from_axis_angle(Vec3::X, -FRAC_PI_2), Vec3::ZERO)
}

/// The rim's barrel radius and the y of its spokes' plane for `tire`.
fn rim_size(tire: &TireShape) -> (f64, f64) {
    let rb = tire.rim_radius - 0.002;
    let hw = 0.5 * 0.84 * tire.width - 0.002;
    (rb, hw - 0.03)
}

/// A rim for `tire`: barrel at the bead seat and a hub on the outer (+y)
/// face; its spokes are [`spokes`].
fn rim(tire: &TireShape, seg: Segments) -> Mesh {
    let (rb, face) = rim_size(tire);
    let hw = face + 0.03;
    let to_y = Quat::from_axis_angle(Vec3::X, -FRAC_PI_2);
    let mut m = lathe(&[[rb - 0.012, -hw], [rb, -hw], [rb, hw], [rb - 0.012, hw]], seg.rim, true).transformed(to_y, Vec3::ZERO);
    m.append(&lathe(&hub_profile(face, seg.hub), seg.hub, false).transformed(to_y, Vec3::ZERO));
    m
}

/// The hub's profile (radius, along the axle) [m]: a 55 mm boss from
/// behind the spokes to just past their face, then a dome (a quarter
/// ellipse) to the axle 28 mm out. No crease where the boss meets the
/// dome, so seen edge-on its outline is round; the dome has a step per six
/// of the hub's `segments` round, up to five (one, a cone, further off).
fn hub_profile(face: f64, segments: usize) -> Vec<[f64; 2]> {
    const R: f64 = 0.055;
    const BOSS: f64 = 0.006;
    const DOME: f64 = 0.022;
    let steps = (segments / 6).clamp(1, 5);
    let mut p = vec![[0.0, face - 0.03], [R, face - 0.03], [R, face + BOSS]];
    for k in 1..=steps {
        let t = FRAC_PI_2 * k as f64 / steps as f64;
        // The last point exactly on the axle: the lathe's pole.
        let r = if k == steps { 0.0 } else { R * t.cos() };
        p.push([r, face + BOSS + DOME * t.sin()]);
    }
    p
}

/// The rim's five spokes, from the hub to the barrel, so its turning shows:
/// spoke k points at angle 2 pi k / 5 from +z towards +x.
fn spokes(tire: &TireShape) -> Mesh {
    let (rb, face) = rim_size(tire);
    let (r0, r1) = (SPOKE_FROM, rb - 0.008);
    let mut m = Mesh::new();
    for k in 0..SPOKES {
        let turn = Quat::from_axis_angle(Vec3::Y, TAU * f64::from(k) / f64::from(SPOKES));
        let spoke = cuboid(Vec3::new(2.0 * SPOKE_HALF_WIDTH, 0.018, r1 - r0));
        m.append(&spoke.transformed(turn, turn.rotate(Vec3::new(0.0, face, 0.5 * (r0 + r1)))));
    }
    m
}

/// The spokes' blur: a flat ring on their outer face, facing +y, from the
/// hub to the barrel; its uv are its own x and z [m] (the angle round it
/// is the spokes' angle).
fn spoke_disc(tire: &TireShape) -> Mesh {
    const SEGMENTS: u32 = 48;
    let (rb, face) = rim_size(tire);
    let (r0, r1, y) = (SPOKE_FROM, rb - 0.008, face + 0.0095);
    let mut m = Mesh::new();
    for k in 0..SEGMENTS {
        let a = TAU * f64::from(k) / f64::from(SEGMENTS);
        for r in [r0, r1] {
            let (x, z) = (r * a.sin(), r * a.cos());
            m.vertices.push(MeshVertex { position: [x as f32, y as f32, z as f32], normal: [0.0, 1.0, 0.0], color: [1.0; 3], uv: [x as f32, z as f32] });
        }
        let (i, j) = (2 * k, 2 * ((k + 1) % SEGMENTS));
        // Counter-clockwise seen from +y.
        m.indices.extend([i, i + 1, j + 1, i, j + 1, j]);
    }
    m
}

/// Whether a wheel turning at `omega` [rad/s] has its spokes drawn
/// blurred, a frame being seen for `shutter` [s].
pub fn spokes_blurred(omega: f64, shutter: f64) -> bool {
    (omega * shutter).abs() > BLUR_FROM
}

/// Mirror `side` (+1 left, -1 right) in the ground frame: its glass's face
/// centre, and its right and up as seen from in front. It is turned so the
/// driver's eye sees along [`MIRROR_AIM`] in it: its normal halves the
/// angle between the way to the eye and that aim.
pub fn mirror_frame(side: f64) -> (Vec3, Vec3, Vec3) {
    let face = Vec3::new(MIRROR_FACE.x, side * MIRROR_FACE.y, MIRROR_FACE.z);
    let aim = Vec3::new(MIRROR_AIM.x, side * MIRROR_AIM.y, MIRROR_AIM.z).try_normalize().unwrap_or(-Vec3::X);
    let to_eye = (crate::cockpit::EYE - face).try_normalize().unwrap_or(-Vec3::X);
    let n = (to_eye + aim).try_normalize().unwrap_or(-Vec3::X);
    let right = Vec3::Z.cross(n).try_normalize().unwrap_or(Vec3::Y);
    (face, right, n.cross(right))
}

/// The rotation taking a part built along +x (into the housing, away from
/// the driver), y and z up onto mirror `side`'s frame.
fn mirror_rotation(side: f64) -> Quat {
    let (_, right, up) = mirror_frame(side);
    let n = right.cross(up);
    // Columns: local x, y, z in the ground frame.
    Quat::from_mat3(&Mat3::from_rows(-n, n.cross(up), up).transpose())
}

/// The silvered face of mirror `side`, half a millimetre proud of the
/// glass: uv 0..1 left to right and bottom to top as seen from in front.
fn mirror_face(side: f64) -> Mesh {
    let (face, right, up) = mirror_frame(side);
    let n = right.cross(up);
    let (hw, hh) = MIRROR_HALF;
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

/// A coil spring up +z, `length` long, round a damper.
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
                center: Vec3::new(coil * a.cos(), coil * a.sin(), wire + (length - 2.0 * wire) * t),
                outline: superellipse(wire, wire, 2.0, 8),
            }
        })
        .collect();
    loft(&sections, true)
}

/// Builds every part from the model's dimensions.
pub fn parts(model: &CarModel) -> Parts {
    parts_at(model, FULL)
}

/// The painted parts built as finely as `seg` says, ground frame (the
/// tires about the y axis, like [`Parts::tires`]), each with its texture
/// coordinates in metres over it (the tires' scaled by
/// [`Panel::texel_scale`]); always the same parts in the same order, so
/// one [`skin_layout`] maps every level of detail.
fn panel_meshes(model: &CarModel, seg: Segments) -> Vec<(Panel, Mesh)> {
    let o = seg.outline;
    let mut panels = vec![
        (Panel::Nose, body_loft(&NOSE, 0.0, o)),
        (Panel::Tub, body_loft(&TUB, 0.0, o)),
        (Panel::EngineCover, body_loft(&ENGINE_COVER, 0.0, o)),
        (Panel::Cowl, body_loft(&COWL, 0.0, o)),
    ];
    let mut plain = Mesh::new();
    for y in [-1.0, 1.0] {
        panels.push((Panel::CockpitSide, body_loft(&COCKPIT_SIDE, y * COCKPIT_SIDE_Y, o)));
        panels.push((Panel::Sidepod, body_loft(&SIDEPOD, y * SIDEPOD_Y, o)));
        // Mirror on a stalk from the cockpit side: a rounded pod behind
        // the glass, turned with it (see `mirror_frame`).
        let (face, ..) = mirror_frame(y);
        let turn = mirror_rotation(y);
        plain.append(&tube(Vec3::new(0.20, y * 0.30, 0.55), face + turn.rotate(Vec3::new(0.03, -0.02 * y, 0.0)), 0.008, seg.tube.min(10)));
        let pod = [sec(0.003, 0.045, -0.026, 0.026, 3.5), sec(0.038, 0.05, -0.03, 0.03, 3.5), sec(0.063, 0.03, -0.018, 0.018, 3.0)];
        plain.append(&body_loft(&pod, 0.0, o).transformed(turn, face));
    }
    // All of it on one spot of the plain patch.
    for v in &mut plain.vertices {
        v.uv = [(0.5 * PLAIN_PATCH) as f32; 2];
    }
    plain.vertices.push(MeshVertex { uv: [0.0; 2], ..plain.vertices[0] });
    plain.vertices.push(MeshVertex { uv: [PLAIN_PATCH as f32; 2], ..plain.vertices[0] });
    panels.push((Panel::Plain, plain));
    for (axle, tire) in model.tires.iter().enumerate() {
        let mut m = tire_shape(tire, seg);
        // Round the tire [m] at its tread, along the profile [m]; both
        // finer by the tires' texel scale. Its colours are the texture's.
        let round = TAU * tire.outer_radius;
        for v in &mut m.vertices {
            v.uv = [(f64::from(v.uv[0]) * round * TIRE_TEXEL_SCALE) as f32, (f64::from(v.uv[1]) * TIRE_TEXEL_SCALE) as f32];
        }
        panels.push((Panel::Tire(axle), m));
    }
    panels
}

/// Where the painted parts lie in the car's texture atlas: packed from
/// the parts at full detail ([`panel_meshes`]).
pub fn skin_layout(model: &CarModel) -> Layout {
    let extents: Vec<_> = panel_meshes(model, FULL).iter().map(|(_, m)| skin::uv_extent(m)).collect();
    Layout::pack(&extents, SKIN_SIZE, SKIN_DENSITY)
}

/// The car's texture images for race numbers `numbers` (a colour layer
/// each, in that order; `livery.rs`), and the layout they are painted in.
pub fn skin_textures(model: &CarModel, numbers: &[u32]) -> MeshTextures {
    let layout = skin_layout(model);
    let panels = panel_meshes(model, FULL);
    let mapped: Vec<Mesh> = panels.iter().enumerate().map(|(k, (_, m))| layout.map(k, m)).collect();
    let parts: Vec<(usize, &Mesh)> = mapped.iter().enumerate().collect();
    let bake = skin::bake(&layout, &parts);
    let kinds: Vec<Panel> = panels.iter().map(|p| p.0).collect();
    crate::livery::car_textures(&layout, &kinds, &bake, &model.tires, numbers)
}

/// The paintwork in one piece and the two tires, their coordinates in the
/// atlas.
fn painted(model: &CarModel, seg: Segments) -> (Mesh, [Mesh; 2]) {
    let layout = skin_layout(model);
    let mut paint = Mesh::new();
    let mut tires = [Mesh::new(), Mesh::new()];
    for (k, (panel, m)) in panel_meshes(model, seg).iter().enumerate() {
        let m = layout.map(k, m);
        match panel {
            Panel::Tire(axle) => tires[*axle] = m,
            Panel::Plain => {
                // Drop the two corner points that only set its extent.
                let mut m = m;
                m.vertices.truncate(m.vertices.len() - 2);
                paint.append(&m);
            }
            _ => paint.append(&m),
        }
    }
    (paint, tires)
}

/// The same, curved parts built as finely as `seg` says.
fn parts_at(model: &CarModel, seg: Segments) -> Parts {
    let o = seg.outline;
    let (paint, textured_tires) = painted(model, seg);
    let mut dark = Mesh::new();
    for y in [-1.0, 1.0] {
        // Radiator inlet, just ahead of the pod's front face.
        let inlet = [sec(0.055, 0.085, 0.075, 0.295, 3.0), sec(0.07, 0.085, 0.075, 0.295, 3.0)];
        dark.append(&body_loft(&inlet, y * SIDEPOD_Y, o));
    }

    // Seat: base and a reclined back, a carbon shell (the weave mapped
    // over each face before it is placed).
    let mut seat = crate::cockpit::box_uv(cuboid(Vec3::new(0.40, 0.44, 0.04))).transformed(Quat::IDENTITY, Vec3::new(-0.33, 0.0, 0.345));
    seat.append(&crate::cockpit::box_uv(cuboid(Vec3::new(0.04, 0.44, 0.30))).transformed(Quat::from_axis_angle(Vec3::Y, -0.25), Vec3::new(-0.50, 0.0, 0.50)));

    // Roll hoop with stays back to the engine bay frame.
    let mut frame = Mesh::new();
    let (xh, r) = (-0.63, 0.018);
    let hoop = [
        Vec3::new(xh + 0.01, -0.24, 0.50),
        Vec3::new(xh, -0.20, HOOP_TOP - 0.07),
        Vec3::new(xh - 0.005, -0.12, HOOP_TOP),
        Vec3::new(xh - 0.005, 0.12, HOOP_TOP),
        Vec3::new(xh, 0.20, HOOP_TOP - 0.07),
        Vec3::new(xh + 0.01, 0.24, 0.50),
    ];
    frame.append(&tube_path(&hoop, r, seg.tube));
    for y in [-1.0, 1.0] {
        frame.append(&tube(Vec3::new(xh - 0.005, y * 0.12, HOOP_TOP), Vec3::new(-0.98, y * 0.15, 0.55), 0.014, seg.tube.min(12)));
    }

    // Bellhousing, gearbox (its axle line through the rear hubs' height)
    // with the selector housing on top, rain light on a post.
    let rear_x = model.axle_x[1];
    let zg = model.radius[1] - 0.02;
    let mut casting = x_cylinder(rear_x + 0.18, rear_x, 0.16, 0.115, 0.0, zg, seg.cylinder);
    casting.append(&x_cylinder(rear_x, rear_x - 0.47, 0.115, 0.10, 0.0, zg, seg.cylinder));
    casting.append(&cuboid(Vec3::new(0.25, 0.12, 0.08)).transformed(Quat::IDENTITY, Vec3::new(rear_x - 0.27, 0.0, zg + 0.11)));
    casting.append(&tube(Vec3::new(rear_x - 0.44, 0.0, zg + 0.07), Vec3::new(rear_x - 0.51, 0.0, zg + 0.16), 0.008, seg.tube.min(8)));
    let lamp = cuboid(Vec3::new(0.03, 0.08, 0.05)).transformed(Quat::IDENTITY, Vec3::new(rear_x - 0.525, 0.0, zg + 0.17));

    // Exhaust out of the right side of the engine cover, back past the
    // gearbox.
    let mut exhaust = tube_path(
        &[
            Vec3::new(-0.70, -0.20, 0.33),
            Vec3::new(-0.86, -0.255, 0.30),
            Vec3::new(-1.10, -0.235, 0.28),
            Vec3::new(rear_x - 0.45, -0.17, 0.30),
        ],
        0.03,
        seg.tube,
    );
    exhaust.append(&tube(Vec3::new(rear_x - 0.45, -0.17, 0.30), Vec3::new(rear_x - 0.56, -0.165, 0.31), 0.036, seg.cylinder.min(16)));

    // Helmet with a dark visor band across its front (vertex colours
    // multiply the paint).
    let (hc, hr) = HELMET;
    let mut helmet = sphere(hr, seg.helmet).transformed(Quat::IDENTITY, hc);
    for v in &mut helmet.vertices {
        let [nx, ny, nz] = v.normal;
        if nx > 0.45 && (-0.12..0.38).contains(&nz) && ny.abs() < 0.85 {
            v.color = [0.04, 0.04, 0.05];
        }
    }
    let visor = sphere(1.0, seg.helmet).scaled(VISOR_HALF).transformed(Quat::IDENTITY, VISOR_CENTRE);
    let suit = body_loft(&DRIVER, 0.0, o);
    // The mirrors' glass: a thin dark slab in each pod's back, its face on
    // `mirror_frame`'s plane (the silvered face is `mirror_face`).
    let mut glass = Mesh::new();
    for y in [-1.0, 1.0] {
        let (face, ..) = mirror_frame(y);
        let turn = mirror_rotation(y);
        glass.append(&cuboid(Vec3::new(0.004, 0.084, 0.044)).transformed(turn, face + turn.rotate(Vec3::new(0.002, 0.0, 0.0))));
    }

    Parts {
        paint,
        dark,
        frame,
        casting,
        exhaust,
        helmet,
        visor,
        suit,
        lamp,
        glass,
        seat,
        tires: textured_tires,
        rims: [rim(&model.tires[0], seg), rim(&model.tires[1], seg)],
        spokes: [spokes(&model.tires[0]), spokes(&model.tires[1])],
        spoke_discs: [spoke_disc(&model.tires[0]), spoke_disc(&model.tires[1])],
        mirrors: [mirror_face(1.0), mirror_face(-1.0)],
        tube: tube(Vec3::ZERO, Vec3::Z, 1.0, seg.tube),
        ball: sphere(1.0, seg.ball),
        springs: [spring(model.spring_length(0)), spring(model.spring_length(1))],
    }
}

// ------------------------------------------------------ levels of detail

/// How much of a car is drawn ([`CarMeshes::instances_at`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Lod {
    /// Every part, each moving as it does: ~130 draws.
    Full,
    /// The body in two pieces with the suspension fixed at ride height in
    /// them, and four whole wheels, steered and turning: 6 draws.
    Mid,
    /// One piece, the wheels at rest: 1 draw.
    Far,
}

/// The pixels per radian [`LOD_DISTANCES`] are for: about a 900 px tall
/// view with a 50 deg vertical field of view (965).
pub const REFERENCE_PIXELS_PER_RADIAN: f64 = 1000.0;
/// Full detail nearer than the first [m], [`Lod::Mid`] nearer than the
/// second, at the reference resolution. At 15 m a wishbone is 1.5 px thick
/// and the car 270 px long; at 60 m a wheel is 9 px tall.
pub const LOD_DISTANCES: [f64; 2] = [15.0, 60.0];

impl Lod {
    /// The level for a car `distance` [m] from the camera of a view with
    /// `pixels_per_radian`; `detail` scales the switch distances (the
    /// quality preset's, 1 at high).
    pub fn pick(distance: f64, pixels_per_radian: f64, detail: f64) -> Lod {
        let scale = pixels_per_radian / REFERENCE_PIXELS_PER_RADIAN * detail;
        if distance < LOD_DISTANCES[0] * scale {
            Lod::Full
        } else if distance < LOD_DISTANCES[1] * scale {
            Lod::Mid
        } else {
            Lod::Far
        }
    }
}

/// The coarser levels' pieces, ground frame (wheels about the y axis like
/// [`Parts::tires`]). Each merges parts of several materials under one, so
/// its vertex colours carry each part's colour.
pub struct LodParts {
    /// [`Lod::Mid`]: the paintwork (body and helmet: each in the
    /// car's livery), the rest of the body with the suspension at ride
    /// height, a whole front and rear wheel (tire, rim, spokes).
    pub mid_paint: Mesh,
    pub mid_helmet: Mesh,
    pub mid_rest: Mesh,
    pub mid_wheels: [Mesh; 2],
    /// [`Lod::Far`]: the bodywork (its texture the livery's
    /// colour), and all the rest, the wheels at rest.
    pub far_paint: Mesh,
    pub far: Mesh,
}

/// What the merged pieces are shaded with: a satin finish for the rest
/// (its metals as grey), the wheels between rubber and alloy, and the
/// whole car in the distance. The paintwork is the livery's.
const MID_REST: Material = Material::glossy([1.0; 3], 0.55);
const MID_WHEEL: Material = Material::glossy([1.0; 3], 0.75);
const FAR_CAR: Material = Material::glossy([1.0; 3], 0.5);
/// The mirrors' faces on cars other than the driver's (whose mirrors show
/// the images the renderer draws for them).
const MIRROR_GLASS: Material = Material::metal([0.9; 3], 0.08);

/// `mesh` with `material`'s colour taken into its vertex colours. A
/// metal's colour is its reflection's; drawn as a dielectric it would be
/// that bright all over, so it goes in at half (what a rough metal
/// averages to under the sky, near enough at this size).
fn tinted(mesh: &Mesh, material: &Material) -> Mesh {
    let mut m = mesh.clone();
    let k = 1.0 - METAL_AS_DIFFUSE * material.metallic;
    for v in &mut m.vertices {
        for (c, b) in v.color.iter_mut().zip(material.base_color) {
            *c *= b * k;
        }
    }
    m
}

/// How much darker a metal goes into a merged piece's colours.
const METAL_AS_DIFFUSE: f32 = 0.5;

/// The rest of the body (all but the paintwork) as one piece.
fn body_rest(p: &Parts) -> Mesh {
    let mut rest = Mesh::new();
    for (m, mat) in [
        (&p.dark, DARK),
        (&p.frame, FRAME),
        (&p.casting, CASTING),
        (&p.exhaust, EXHAUST),
        (&p.visor, VISOR),
        (&p.suit, SUIT),
        (&p.lamp, LAMP),
        (&p.glass, GLASS),
        (&p.seat, SEAT),
    ] {
        rest.append(&tinted(m, &mat));
    }
    rest
}

/// The suspension of all four corners at ride height, straight ahead
/// (links, and joints if `seg` has them; the springs are lost in the
/// dampers at this size); nothing if `seg` leaves it out.
fn suspension_at_rest(model: &CarModel, seg: Segments) -> Mesh {
    let wheels = [WheelState::default(); 4];
    let mut m = Mesh::new();
    if !seg.suspension {
        return m;
    }
    for corner in 0..4 {
        let parts = model.corner_parts(corner, &wheels);
        for l in &parts.links {
            if l.part == Part::Disc {
                m.append(&tinted(&disc_mesh(seg.disc).transformed(z_to((l.b - l.a).try_normalize().unwrap_or(Vec3::Z)), l.a), &material(l.part)));
            } else if (l.b - l.a).length() > 1e-6 {
                m.append(&tinted(&tube(l.a, l.b, l.radius, seg.tube), &material(l.part)));
            }
        }
        for &(p, r) in parts.joints.iter().filter(|_| seg.joints) {
            m.append(&tinted(&sphere(r, seg.ball).transformed(Quat::IDENTITY, p), &JOINT));
        }
    }
    m
}

/// A whole wheel: tire, rim and (if `seg` has them) spokes about the y
/// axis, rim face to +y.
fn wheel_piece(tire: &TireShape, seg: Segments) -> Mesh {
    let mut m = tinted(&tire_mesh(tire, seg), &RUBBER);
    m.append(&tinted(&rim(tire, seg), &ALLOY));
    if seg.spokes {
        m.append(&tinted(&spokes(tire), &ALLOY));
    }
    m
}

/// The steering wheel in one piece, its parts' colours in its vertex
/// colours, in its own frame (`cockpit::wheel_pose`): what the other cars'
/// drivers hold (the driver's own is `cockpit.rs`, in its materials).
fn steering_wheel_piece(segments: usize, around: usize) -> Mesh {
    use crate::cockpit::{ANODISED, BOSS, MARKER, SUEDE};
    let (rim, spokes, marker) = crate::cockpit::wheel_parts(segments, around);
    let mut m = tinted(&rim, &SUEDE);
    m.append(&tinted(&spokes, &ANODISED));
    m.append(&tinted(&crate::cockpit::boss().transformed(crate::cockpit::column_turn(), Vec3::ZERO), &BOSS));
    m.append(&tinted(&marker, &MARKER));
    m
}

/// The same, straight ahead in the ground frame.
fn steering_wheel(segments: usize, around: usize) -> Mesh {
    let pose = crate::cockpit::wheel_pose(0.0);
    steering_wheel_piece(segments, around).transformed(pose.rotation, pose.translation)
}

/// Builds the coarser levels from the model's dimensions.
pub fn lod_parts(model: &CarModel) -> LodParts {
    let mid = parts_at(model, MID);
    let mut mid_rest = body_rest(&mid);
    mid_rest.append(&suspension_at_rest(model, MID));
    // The driver's arms and the steering wheel, straight ahead.
    mid_rest.append(&crate::arms::merged(0.0, crate::arms::MID));
    mid_rest.append(&steering_wheel(16, 6));
    let mid_wheels = [wheel_piece(&model.tires[0], MID), wheel_piece(&model.tires[1], MID)];
    let far_parts = parts_at(model, FAR);
    let far_paint = far_parts.paint.clone();
    let mut far = body_rest(&far_parts);
    // The helmet a few pixels across: in the first livery's colour.
    far.append(&tinted(&far_parts.helmet, &HELMET_PAINT));
    far.append(&suspension_at_rest(model, FAR));
    for corner in 0..4 {
        let t = model.wheel_pose(corner, &WheelState::default());
        far.append(&wheel_piece(&model.tires[corner / 2], FAR).transformed(t.rotation, t.translation));
    }
    LodParts { mid_paint: mid.paint, mid_helmet: mid.helmet, mid_rest, mid_wheels, far_paint, far }
}

// ----------------------------------------------------------- on the GPU

/// The car's meshes on the GPU, every level of detail.
pub struct CarMeshes {
    model: CarModel,
    ids: Ids,
    lod: LodIds,
    /// The parts a glTF model brings (`visual.rs`, APE-192), drawn in
    /// place of the procedural ones.
    look: ModelParts<MeshId>,
    /// The race numbers with a colour layer of their own, in layer order
    /// (`livery.rs`).
    numbers: Vec<u32>,
    /// The cockpit's texture layers (`cockpit_layers`).
    cockpit_layers: TextureLayers,
    /// The driver's eye, ground frame (the model's, else `cockpit::EYE`).
    eye: Vec3,
    spring_length: [f64; 2],
    /// Whether the rain lights are on (every car's: the track is wet or
    /// it rains).
    rain_light: bool,
}

struct LodIds {
    mid_paint: MeshId,
    mid_helmet: MeshId,
    mid_rest: MeshId,
    mid_wheels: [MeshId; 2],
    far_paint: MeshId,
    far: MeshId,
}

struct Ids {
    body: Vec<(MeshId, Material)>,
    /// The driver's upper arm and the forearms with their gloves, left
    /// and right (`arms.rs`); the steering wheel the other cars' drivers
    /// hold.
    upper_arm: MeshId,
    forearms: [MeshId; 2],
    steering_wheel: MeshId,
    /// The rain light a little larger than it is, for the coarser levels
    /// (drawn over the merged body's dark one).
    lamp: MeshId,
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

/// Meshes (as `T`) and how each is shaded.
type Shaded<T> = Vec<(T, Shading)>;

/// A model's parts (`visual::VisualModel`), each mesh as `T`: its index
/// among the meshes prepared, then its id on the GPU.
struct ModelParts<T> {
    body: Option<[Shaded<T>; 3]>,
    wheels: Option<[[Shaded<T>; 2]; 3]>,
    steering_wheel: Option<(Transform, Shaded<T>)>,
    glass: Shaded<T>,
    /// The mirrors' faces and the quads the driver's car shows the mirror
    /// images on.
    mirrors: Option<[(MirrorFace, T); 2]>,
}

impl<T: Copy> ModelParts<T> {
    fn map<U>(&self, f: &impl Fn(T) -> U) -> ModelParts<U> {
        let list = |l: &Vec<(T, Shading)>| l.iter().map(|&(t, s)| (f(t), s)).collect::<Vec<_>>();
        ModelParts {
            body: self.body.as_ref().map(|b| b.each_ref().map(list)),
            wheels: self.wheels.as_ref().map(|w| w.each_ref().map(|axles| axles.each_ref().map(list))),
            steering_wheel: self.steering_wheel.as_ref().map(|(pivot, l)| (*pivot, list(l))),
            glass: list(&self.glass),
            mirrors: self.mirrors.map(|m| m.map(|(face, t)| (face, f(t)))),
        }
    }
}

/// A car's meshes made and packed into GPU memory (`CarMeshes::prepare`,
/// on any thread: a front end's worker), for `CarMeshes::upload` to give
/// their ids on the render thread without uploading anything.
pub struct PreparedCar {
    model: CarModel,
    packed: PackedMeshes,
    textures: UploadedMeshTextures,
    numbers: Vec<u32>,
    look: ModelParts<usize>,
    cockpit_layers: TextureLayers,
    eye: Vec3,
}

impl CarMeshes {
    /// Make the car's meshes and upload them (`prepare`, then `upload`),
    /// with the race numbers 1 to `numbers`.
    pub fn new(renderer: &mut Renderer, model: CarModel, numbers: u32) -> Result<Self, Box<dyn std::error::Error + Send + Sync>> {
        let prepared = Self::prepare(&renderer.packer(), model, numbers)?;
        Ok(Self::upload(renderer, prepared))
    }

    /// The CPU half and the copy: every level of detail's meshes made and
    /// packed into one GPU buffer, in the order `upload` hands out their
    /// ids. A car whose file names a model (`[visual] model`) reads it
    /// here.
    pub fn prepare(packer: &MeshPacker, model: CarModel, numbers: u32) -> Result<PreparedCar, Box<dyn std::error::Error + Send + Sync>> {
        let visual = model.visual.as_deref().map(VisualModel::load).transpose()?;
        if let (Some(v), Some(path)) = (&visual, &model.visual) {
            let [full, mid, far] = v.triangles();
            println!("car model: {} ({full} triangles near, {mid} mid, {far} far)", path.display());
            for w in &v.warnings {
                eprintln!("car model: {w}");
            }
        }
        let p = parts(&model);
        let l = lod_parts(&model);
        let (lo, hi) = p.lamp.bounds();
        let lamp = cuboid(hi - lo + Vec3::new(0.004, 0.004, 0.004)).transformed(Quat::IDENTITY, (lo + hi) * 0.5);
        let arms = [crate::arms::upper_arm(crate::arms::FULL), crate::arms::forearm(crate::arms::FULL), crate::arms::forearm_right(crate::arms::FULL)];
        let steering_wheel = steering_wheel_piece(48, 8);
        let mut meshes: Vec<&Mesh> = p.body().to_vec();
        meshes.extend([&lamp, &arms[0], &arms[1], &arms[2], &steering_wheel]);
        for pair in [&p.tires, &p.rims, &p.spokes, &p.spoke_discs, &p.mirrors] {
            meshes.extend(pair);
        }
        let disc = disc_mesh(FULL.disc);
        meshes.extend([&p.tube, &disc, &p.ball, &p.springs[0], &p.springs[1]]);
        meshes.extend([&l.mid_paint, &l.mid_helmet, &l.mid_rest, &l.mid_wheels[0], &l.mid_wheels[1], &l.far_paint, &l.far]);
        // The model's meshes after the procedural car's, each named by its
        // place in the list.
        let quads = visual.as_ref().and_then(|v| v.mirrors).map(|m| m.map(|f| f.quad()));
        let mut look = ModelParts { body: None, wheels: None, steering_wheel: None, glass: Vec::new(), mirrors: None };
        if let Some(v) = &visual {
            // Their places first, then the meshes in the same order.
            let mut next = meshes.len();
            let mut take = |pieces: &[Piece]| {
                let l: Vec<(usize, Shading)> = pieces.iter().enumerate().map(|(k, p)| (next + k, p.shading)).collect();
                next += pieces.len();
                l
            };
            look.body = v.body.as_ref().map(|b| b.each_ref().map(|l| take(l)));
            look.wheels = v.wheels.as_ref().map(|w| w.each_ref().map(|axles| axles.each_ref().map(|l| take(l))));
            look.steering_wheel = v.steering_wheel.as_ref().map(|(pivot, l)| (*pivot, take(l)));
            look.glass = take(&v.mirror_glass);
            if let Some(faces) = v.mirrors {
                look.mirrors = Some([(faces[0], next), (faces[1], next + 1)]);
            }
            let all = v.body.iter().flatten().chain(v.wheels.iter().flatten().flatten()).chain(v.steering_wheel.iter().map(|s| &s.1)).chain(std::iter::once(&v.mirror_glass));
            for pieces in all {
                meshes.extend(pieces.iter().map(|p| &p.mesh));
            }
            if let Some(q) = &quads {
                meshes.extend(q.iter());
            }
        }
        let packed = packer.pack_meshes(&meshes)?;
        // The paint and tires' images: a colour layer per number (not
        // needed when the model brings the body and the wheels); then the
        // cockpit's (`cockpit::print_textures`); then the model's.
        let numbers: Vec<u32> = (1..=numbers.max(1)).collect();
        let procedural_skin = visual.as_ref().is_none_or(|v| v.body.is_none() || v.wheels.is_none());
        let mut textures = if procedural_skin { skin_textures(&model, &numbers) } else { MeshTextures { size: SKIN_SIZE, ..MeshTextures::default() } };
        let next_layers = |t: &MeshTextures| TextureLayers { color: Some(t.color.len() as u16), orm: Some(t.orm.len() as u16), normal: Some(t.normal.len() as u16) };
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
        let textures = textures.pack()?;
        let textures = packer.upload_mesh_textures(&textures)?;
        let eye = visual.as_ref().and_then(|v| v.eye).unwrap_or(crate::cockpit::EYE);
        Ok(PreparedCar { model, packed, textures, numbers, look, cockpit_layers, eye })
    }

    /// The render thread's half: the packed meshes get their ids. No
    /// upload, no wait.
    pub fn upload(renderer: &mut Renderer, prepared: PreparedCar) -> Self {
        let PreparedCar { model, packed, textures, numbers, look, cockpit_layers, eye } = prepared;
        renderer.set_uploaded_mesh_textures(textures);
        let given = renderer.add_packed_meshes(packed);
        let mut it = given.iter().copied();
        let mut next = || it.next().expect("as many ids as meshes prepared");
        let body = BODY_MATERIALS.iter().map(|&mat| (next(), mat)).collect();
        let ids = Ids {
            body,
            lamp: next(),
            upper_arm: next(),
            forearms: [next(), next()],
            steering_wheel: next(),
            tires: [next(), next()],
            rims: [next(), next()],
            spokes: [next(), next()],
            spoke_discs: [next(), next()],
            mirrors: [next(), next()],
            tube: next(),
            disc: next(),
            ball: next(),
            springs: [next(), next()],
        };
        let lod = LodIds {
            mid_paint: next(),
            mid_helmet: next(),
            mid_rest: next(),
            mid_wheels: [next(), next()],
            far_paint: next(),
            far: next(),
        };
        let look = look.map(&|k: usize| given[k]);
        let spring_length = [model.spring_length(0), model.spring_length(1)];
        Self { model, ids, lod, look, numbers, cockpit_layers, eye, spring_length, rain_light: false }
    }

    /// Every mesh this car uploaded, for `Renderer::remove_meshes` when
    /// another car takes its place.
    pub fn mesh_ids(&self) -> Vec<MeshId> {
        let (i, l) = (&self.ids, &self.lod);
        let mut ids: Vec<MeshId> = i.body.iter().map(|b| b.0).collect();
        ids.extend([i.upper_arm, i.steering_wheel, i.lamp, i.tube, i.disc, i.ball, l.mid_paint, l.mid_helmet, l.mid_rest, l.far_paint, l.far]);
        for pair in [i.forearms, i.tires, i.rims, i.spokes, i.spoke_discs, i.mirrors, i.springs, l.mid_wheels] {
            ids.extend(pair);
        }
        let m = &self.look;
        let lists = m.body.iter().flatten().chain(m.wheels.iter().flatten().flatten()).chain(m.steering_wheel.iter().map(|s| &s.1)).chain(std::iter::once(&m.glass));
        for list in lists {
            ids.extend(list.iter().map(|p| p.0));
        }
        ids.extend(m.mirrors.iter().flatten().map(|f| f.1));
        ids
    }

    /// Turns the rain lights on or off: on when the track is wet or it
    /// rains, as the rules ask.
    pub fn set_rain_light(&mut self, on: bool) {
        self.rain_light = on;
    }

    /// What the rain light is drawn with now.
    fn lamp(&self) -> Material {
        if self.rain_light { LAMP_LIT } else { LAMP }
    }

    /// The driver's eye, ground frame: the model's (`eye`), else the
    /// procedural car's (`cockpit::EYE`).
    pub fn eye(&self) -> Vec3 {
        self.eye
    }

    /// The left mirror's glass, ground frame: where a mirror shot looks.
    pub fn mirror_face(&self) -> Vec3 {
        match &self.look.mirrors {
            Some(m) => m[0].0.centre,
            None => mirror_frame(1.0).0,
        }
    }

    /// Whether the procedural cockpit (`cockpit.rs`: dash, steering wheel)
    /// goes with this car: not when a model brings the body.
    pub fn draws_cockpit(&self) -> bool {
        self.look.body.is_none()
    }

    /// The mirrors' glass in the world, left then right, for the renderer
    /// to draw their images (the faces `instances` draws show them as
    /// mirror 0 and 1).
    pub fn mirrors(&self, s: &Snapshot) -> [Mirror; 2] {
        let pose = s.pose();
        let lift = Vec3::new(0.0, 0.0, -self.model.cg_height);
        let faces = match &self.look.mirrors {
            Some(m) => m.map(|(f, _)| f),
            None => [1.0, -1.0].map(|side| {
                let (centre, right, up) = mirror_frame(side);
                MirrorFace { centre, right, up, half: MIRROR_HALF }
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

    /// The driver's car posed from `s`, in full, appended to `out`.
    /// `shutter` [s] is how long a frame is seen: spokes that turn more than
    /// [`BLUR_FROM`] in it are drawn blurred.
    pub fn instances(&self, s: &Snapshot, shutter: f64, out: &mut Vec<MeshInstance>) {
        self.instances_at(s, shutter, Lod::Full, true, out);
    }

    /// The colour layer car `number` is painted with: its own, or (no
    /// number, or one past those prepared) the first.
    fn layer(&self, number: u32) -> u16 {
        self.numbers.iter().position(|&n| n == number).unwrap_or(0) as u16
    }

    /// The cockpit's texture layers, uploaded with the car's: after every
    /// livery's colour and the car's orm and normals.
    pub fn cockpit_layers(&self) -> TextureLayers {
        self.cockpit_layers
    }

    /// What a model's piece is drawn with now.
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

    /// A car posed from `s` at level of detail `lod`, in the livery and
    /// with the number of `s.number`, appended to `out`. `own`: the
    /// driver's car, whose mirrors show the renderer's mirror images;
    /// another car's are plain glass.
    pub fn instances_at(&self, s: &Snapshot, shutter: f64, lod: Lod, own: bool, out: &mut Vec<MeshInstance>) {
        let m = &self.model;
        let q = s.orientation;
        // Ground frame -> world.
        let pose = s.pose();
        let lift = Vec3::new(0.0, 0.0, -m.cg_height);
        let world = |p: Vec3| pose.transform_point(p + lift);
        let level = match lod {
            Lod::Full => 0,
            Lod::Mid => 1,
            Lod::Far => 2,
        };
        match &self.look.body {
            Some(body) => {
                for &(id, sh) in &body[level] {
                    out.push(MeshInstance::new(id, world(Vec3::ZERO), q, self.shade(sh)));
                }
                if lod == Lod::Full {
                    if let Some((pivot, pieces)) = &self.look.steering_wheel {
                        let turn = Quat::from_axis_angle(Vec3::X, -s.steering_wheel_angle);
                        for &(id, sh) in pieces {
                            out.push(MeshInstance::new(id, world(pivot.translation), q * pivot.rotation * turn, self.shade(sh)));
                        }
                    }
                    for &(id, sh) in &self.look.glass {
                        out.push(MeshInstance::new(id, world(Vec3::ZERO), q, self.shade(sh)));
                    }
                    if own && let Some(faces) = &self.look.mirrors {
                        for (k, (_, id)) in faces.iter().enumerate() {
                            out.push(MeshInstance::new(*id, world(Vec3::ZERO), q, Material::mirror(k as u32)));
                        }
                    }
                }
            }
            None => self.procedural_body(s, lod, own, out),
        }
        match &self.look.wheels {
            Some(wheels) => {
                for (i, w) in s.wheels.iter().enumerate() {
                    let t = m.wheel_pose(i, w);
                    for &(id, sh) in &wheels[level][i / 2] {
                        out.push(MeshInstance::new(id, world(t.translation), q * t.rotation, self.shade(sh)));
                    }
                }
            }
            // The procedural far body has its wheels in it.
            None if lod == Lod::Far && self.look.body.is_none() => {}
            None if lod == Lod::Full => self.procedural_wheels(s, shutter, out),
            None => {
                for (i, w) in s.wheels.iter().enumerate() {
                    let t = m.wheel_pose(i, w);
                    out.push(MeshInstance::new(self.lod.mid_wheels[i / 2], world(t.translation), q * t.rotation, MID_WHEEL));
                }
            }
        }
    }

    /// The procedural body, at `lod`: in full, everything on the body with
    /// the suspension, the driver's arms and the steering wheel; coarser,
    /// its merged pieces (the far one with the wheels in it).
    fn procedural_body(&self, s: &Snapshot, lod: Lod, own: bool, out: &mut Vec<MeshInstance>) {
        let m = &self.model;
        let ids = &self.ids;
        let q = s.orientation;
        let pose = s.pose();
        let lift = Vec3::new(0.0, 0.0, -m.cg_height);
        let world = |p: Vec3| pose.transform_point(p + lift);
        let livery = Livery::of(s.number);
        let layer = self.layer(s.number);
        match lod {
            Lod::Full => {}
            Lod::Mid => {
                out.push(MeshInstance::new(self.lod.mid_paint, world(Vec3::ZERO), q, paint_material(layer)));
                out.push(MeshInstance::new(self.lod.mid_helmet, world(Vec3::ZERO), q, livery.helmet_material()));
                out.push(MeshInstance::new(self.lod.mid_rest, world(Vec3::ZERO), q, MID_REST));
                // A lit rain light shows from far off: drawn over the
                // merged body's.
                if self.rain_light {
                    out.push(MeshInstance::new(ids.lamp, world(Vec3::ZERO), q, LAMP_LIT));
                }
                return;
            }
            Lod::Far => {
                out.push(MeshInstance::new(self.lod.far_paint, world(Vec3::ZERO), q, paint_material(layer)));
                out.push(MeshInstance::new(self.lod.far, world(Vec3::ZERO), q, FAR_CAR));
                return;
            }
        }
        for &(id, mat) in &ids.body {
            let mat = if mat == LAMP {
                self.lamp()
            } else if mat == PAINT {
                paint_material(layer)
            } else if mat == HELMET_PAINT {
                livery.helmet_material()
            } else {
                mat
            };
            out.push(MeshInstance::new(id, world(Vec3::ZERO), q, mat));
        }
        for (k, &id) in ids.mirrors.iter().enumerate() {
            let glass = if own { Material::mirror(k as u32) } else { MIRROR_GLASS };
            out.push(MeshInstance::new(id, world(Vec3::ZERO), q, glass));
        }
        // The driver's arms on the wheel; the other cars' drivers' wheels
        // (the driver's own is the cockpit's).
        for (arm, forearm) in crate::arms::pose(s.steering_wheel_angle).into_iter().zip(ids.forearms) {
            out.push(MeshInstance::new(ids.upper_arm, world(arm.shoulder), q * arm.upper_arm(), SUIT));
            out.push(MeshInstance::new(forearm, world(arm.elbow), q * arm.forearm, SLEEVE_AND_GLOVE));
        }
        if !own {
            let wheel = crate::cockpit::wheel_pose(s.steering_wheel_angle);
            out.push(MeshInstance::new(ids.steering_wheel, world(wheel.translation), q * wheel.rotation, MID_REST));
        }
        for i in 0..4 {
            let parts = m.corner_parts(i, &s.wheels);
            for l in &parts.links {
                let d = l.b - l.a;
                let Some(dir) = d.try_normalize() else { continue };
                if l.part == Part::Disc {
                    // Iron glowing as hot as it is (APE-222).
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
            // Spring on the damper's top part, stretched to its length now.
            let (lo, hi) = parts.spring;
            if let Some(dir) = (hi - lo).try_normalize() {
                let len = SPRING_SPAN * (hi - lo).length();
                let mut inst = MeshInstance::new(ids.springs[i / 2], world(hi - dir * len), q * z_to(dir), SPRING);
                inst.scale = Vec3::new(1.0, 1.0, len / self.spring_length[i / 2]);
                out.push(inst);
            }
        }
    }

    /// The procedural wheels in full: tire, rim, and the spokes or their
    /// blur.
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
            out.push(MeshInstance::new(ids.rims[i / 2], pos, rot, RIM));
            if spokes_blurred(w.omega, shutter) {
                let blur = ALLOY.spokes((w.omega * shutter) as f32, SPOKES, SPOKE_HALF_WIDTH as f32);
                out.push(MeshInstance::new(ids.spoke_discs[i / 2], pos, rot, blur));
            } else {
                out.push(MeshInstance::new(ids.spokes[i / 2], pos, rot, ALLOY));
            }
        }
    }
}

impl ModelParts<usize> {
    /// Every textured material's layers moved up by `base`.
    fn with_layers(self, base: TextureLayers) -> Self {
        let shift = |l: Vec<(usize, Shading)>| l.into_iter().map(|(k, s)| (k, s.offset(base))).collect::<Vec<_>>();
        ModelParts {
            body: self.body.map(|b| b.map(shift)),
            wheels: self.wheels.map(|w| w.map(|axles| axles.map(shift))),
            steering_wheel: self.steering_wheel.map(|(p, l)| (p, shift(l))),
            glass: shift(self.glass),
            mirrors: self.mirrors,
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
        CarModel::new(&def())
    }

    fn wheel(travel: f64, camber: f64, steer: f64, spin: f64) -> WheelState {
        WheelState { travel, camber, steer, spin, ..WheelState::default() }
    }

    fn close(a: Vec3, b: Vec3, tol: f64) -> bool {
        (a - b).length() < tol
    }

    #[test]
    fn every_part_is_closed_with_unit_outward_normals() {
        let p = parts(&model());
        for (name, m) in p.all() {
            assert!(m.triangle_count() > 0, "{name}: empty");
            assert!(m.signed_volume() > 0.0, "{name} inside out");
            assert!(m.min_normal_agreement() > 0.0, "{name}: a normal points inwards");
            assert!(m.max_normal_length_error() < 1e-5, "{name}: normals not unit");
            assert_eq!(m.degenerate_triangles(), 0, "{name}: degenerate triangles");
            assert_eq!(m.open_edges(), 0, "{name}: not closed");
            assert!(m.vertices.iter().all(|v| v.position.iter().chain(&v.normal).all(|c| c.is_finite())), "{name}: not finite");
        }
    }

    /// The tires and rims are the car file's sizes, and the rim sits inside
    /// the tire's bead.
    #[test]
    fn wheels_match_the_car_file() {
        let (d, m) = (def(), model());
        let p = parts(&m);
        for (a, tire) in [(0, &d.front_tire), (1, &d.rear_tire)] {
            let (lo, hi) = p.tires[a].bounds();
            assert!((hi.z - tire.mf.unloaded_radius).abs() < 1e-3 && (lo.z + tire.mf.unloaded_radius).abs() < 1e-3);
            let width = hi.y - lo.y;
            assert!(width > tire.structure.tread_width && width < 1.2 * tire.structure.tread_width, "section width {width}");
            let rim_r = p.rims[a].vertices.iter().map(|v| f64::from(v.position[0]).hypot(f64::from(v.position[2]))).fold(0.0, f64::max);
            assert!(rim_r < RIM_RADIUS && rim_r > RIM_RADIUS - 0.01);
            // The rim's hub and spokes are on its outer (+y) face, the
            // spokes' blur on their outer face, as far out as they reach.
            let mean_y = |m: &Mesh| m.vertices.iter().map(|v| f64::from(v.position[1])).sum::<f64>() / m.vertices.len() as f64;
            assert!(mean_y(&p.rims[a]) > 0.01, "rim face at {}", mean_y(&p.rims[a]));
            let spoke_out = p.spokes[a].vertices.iter().map(|v| f64::from(v.position[1])).fold(f64::MIN, f64::max);
            let disc_y = mean_y(&p.spoke_discs[a]);
            assert!(disc_y > spoke_out && disc_y < spoke_out + 0.001, "disc at {disc_y}, spokes to {spoke_out}");
            let reach = |m: &Mesh| m.vertices.iter().map(|v| f64::from(v.position[0]).hypot(f64::from(v.position[2]))).fold(0.0, f64::max);
            assert!((reach(&p.spoke_discs[a]) - reach(&p.spokes[a])).abs() < 0.002);
        }
        assert_eq!(m.axle_x[0] - m.axle_x[1], d.params.geometry.wheelbase);
        assert_eq!(m.track, [d.params.geometry.track_front, d.params.geometry.track_rear]);
    }

    /// The bodywork stays inside the wheels (with the fronts at full lock),
    /// above the ground, and spans the car sensibly around the axles.
    #[test]
    fn body_fits_between_the_wheels() {
        let (d, m) = (def(), model());
        let p = parts(&m);
        let lock = d.params.steering.max_wheel_angle_deg.to_radians();
        let (mut lo, mut hi) = (Vec3::new(f64::MAX, f64::MAX, f64::MAX), Vec3::new(f64::MIN, f64::MIN, f64::MIN));
        for mesh in p.body() {
            for v in &mesh.vertices {
                let q = Vec3::new(f64::from(v.position[0]), f64::from(v.position[1]), f64::from(v.position[2]));
                lo = Vec3::new(lo.x.min(q.x), lo.y.min(q.y), lo.z.min(q.z));
                hi = Vec3::new(hi.x.max(q.x), hi.y.max(q.y), hi.z.max(q.z));
                assert!(q.z > 0.02, "bodywork scrapes the ground at {q:?}");
                // Clear of every wheel at rest, at full lock either way and
                // 40 mm into bump or droop (the tire as a box round it).
                for i in 0..4 {
                    let a = i / 2;
                    let steers: &[f64] = if a == 0 { &[0.0, lock, -lock] } else { &[0.0] };
                    for &steer in steers {
                        for travel in [-0.04, 0.0, 0.04] {
                            let t = m.wheel_pose(i, &wheel(travel, 0.0, steer, 0.0));
                            let local = t.inverse_transform_point(q);
                            let (r, hw) = (m.tires[a].outer_radius + 0.01, 0.5 * m.tires[a].width + 0.01);
                            let inside = local.x.hypot(local.z) < r && local.y.abs() < hw;
                            assert!(!inside, "bodywork at {q:?} inside wheel {i} (steer {steer:.2}, travel {travel})");
                        }
                    }
                }
            }
        }
        let [xf, xr] = m.axle_x;
        // Nose ahead of the front wheels, gearbox past the rears, but no
        // more than a typical FF1600's overhangs.
        assert!(hi.x > xf + m.tires[0].outer_radius && hi.x < xf + 0.8, "nose at {}", hi.x);
        assert!(lo.x < xr - m.tires[1].outer_radius && lo.x > xr - 0.8, "tail at {}", lo.x);
        // Narrower than the tracks less the tires; symmetric.
        let inner = (0.5 * m.track[1] - 0.5 * m.tires[1].width).min(0.5 * m.track[0] - 0.5 * m.tires[0].width);
        assert!(hi.y < inner && (hi.y + lo.y).abs() < 1e-3, "body half width {}", hi.y);
        // Roll hoop over the helmet.
        let (hc, hr) = HELMET;
        assert!(hi.z > hc.z + hr + 0.05);
    }

    /// The spoke blur covers where the spokes are: across the disc, the
    /// share it shows unblurred is the spokes' (the renderer's coverage of
    /// a ring at no sweep), and the spokes lie where coverage says.
    #[test]
    fn the_spoke_blur_matches_the_spokes() {
        let m = model();
        let p = parts(&m);
        let (rb, _) = rim_size(&m.tires[0]);
        for k in 0..SPOKES {
            let a = TAU * f64::from(k) / f64::from(SPOKES);
            let r = 0.5 * (SPOKE_FROM + rb);
            assert_eq!(apex_render::effects::spoke_coverage(a, r, SPOKES, SPOKE_HALF_WIDTH, 0.0), 1.0);
            // A spoke's centre line is where the coverage says.
            let near = p.spokes[0].vertices.iter().any(|v| {
                let (x, z) = (f64::from(v.position[0]), f64::from(v.position[2]));
                (x.atan2(z).rem_euclid(TAU) - a).abs() < 0.3 && x.hypot(z) > r
            });
            assert!(near, "spoke {k}");
        }
        // Blurred once a frame sweeps past the threshold, either way: at
        // 240 Hz from about 29 rad/s (8 m/s on these wheels).
        let shutter = 1.0 / 240.0;
        assert!(!spokes_blurred(20.0, shutter) && spokes_blurred(40.0, shutter) && spokes_blurred(-40.0, shutter));
    }

    /// Each mirror shows the driver what is behind the car on its side,
    /// level: the line of sight from the eye to the glass's centre,
    /// reflected, runs back along the car; the glass sits in its pod's
    /// back and faces the eye.
    #[test]
    fn the_mirrors_look_back_along_the_car() {
        let eye = crate::cockpit::EYE;
        for side in [1.0, -1.0] {
            let (face, right, up) = mirror_frame(side);
            let n = right.cross(up);
            assert!((n.length() - 1.0).abs() < 1e-12 && right.dot(up).abs() < 1e-12);
            assert!(up.z > 0.95 && right.z.abs() < 1e-12, "upright, level");
            let d = (face - eye).try_normalize().unwrap();
            let seen = d - n * (2.0 * d.dot(n));
            assert!(seen.x < -0.99 && seen.y * side > 0.0 && seen.z.abs() < 0.05, "side {side}: sees along {seen:?}");
            assert!((eye - face).dot(n) > 0.0, "faces the eye");
            // The pod and glass are built along +x into the housing.
            let rot = mirror_rotation(side);
            assert!((rot.rotate(Vec3::X) + n).length() < 1e-9 && (rot.rotate(Vec3::Z) - up).length() < 1e-9);
        }
        // The left and right mirrors mirror each other.
        let ((l, ..), (r, ..)) = (mirror_frame(1.0), mirror_frame(-1.0));
        assert!((l.y + r.y).abs() < 1e-12 && l.x == r.x && l.z == r.z);
    }

    #[test]
    fn wheel_pose_follows_steer_spin_travel_and_camber() {
        let m = model();
        for i in 0..4 {
            let s = side(i);
            let rest = m.wheel_pose(i, &wheel(0.0, 0.0, 0.0, 0.0));
            // At rest: a radius above the design patch, upright.
            assert!(close(rest.translation, m.design_patch(i) + Vec3::new(0.0, 0.0, m.radius[i / 2]), 1e-9), "corner {i}: {:?}", rest.translation);
            // The rim's face (+y in the mesh) looks outboard.
            assert!(rest.rotation.rotate(Vec3::Y).y * s > 0.99);

            // Travel: the hub rises with the bump (the patch moves as the
            // kinematics say, so not exactly).
            let bump = m.wheel_pose(i, &wheel(0.03, 0.0, 0.0, 0.0));
            assert!((bump.translation.z - rest.translation.z - 0.03).abs() < 1e-3);

            // Camber: the top of the wheel leans to +y for positive ISO
            // inclination.
            let leaned = m.wheel_pose(i, &wheel(0.0, 0.05, 0.0, 0.0));
            let top = leaned.rotation.rotate(Vec3::Z);
            assert!((top.y - 0.05f64.sin()).abs() < 1e-9 && top.x.abs() < 1e-9);

            // Spin: a quarter turn rolling forward takes the top forward.
            let spun = m.wheel_pose(i, &wheel(0.0, 0.0, 0.0, FRAC_PI_2));
            assert!(close(spun.rotation.rotate(Vec3::Z), Vec3::X, 1e-9), "corner {i}");
            // Spin turns about the axle only: the axle stays put.
            assert!(close(spun.rotation.rotate(Vec3::Y), rest.rotation.rotate(Vec3::Y), 1e-9));

            // Steer: the wheel's heading turns by the steer angle.
            let steered = m.wheel_pose(i, &wheel(0.0, 0.0, 0.3, 0.0));
            let axle = steered.rotation.rotate(Vec3::Y) * s;
            let heading = (-axle.x).atan2(axle.y);
            assert!((heading - 0.3).abs() < 1e-9, "corner {i}: heading {heading}");
            if i < 2 {
                // Fronts turn about the steering axis, inboard of the hub:
                // the hub swings round it (scrub), it does not turn in place.
                let moved = steered.translation - rest.translation;
                assert!(moved.length() > 0.005 && moved.length() < 0.05, "corner {i}: hub moved {moved:?}");
                assert!(moved.x * s < 0.0, "left hub moves back on left steer");
            }
        }
    }

    /// A settled car: every tire meets the ground under it, whatever the
    /// body's attitude; and on the brakes the car pitches nose down.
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
                // Lowest point of the tire's tread circle in the world.
                let axle = (snap.orientation * wp.rotation).rotate(Vec3::Y);
                let down = (Vec3::new(0.0, 0.0, -1.0) - axle * -axle.z).try_normalize().unwrap();
                let bottom = centre + down * m.tires[i / 2].outer_radius;
                // Sunk by the tire's deflection (a few mm), not floating.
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
                // Turning left: rolls right (the left side rises), the
                // right wheels go into bump.
                assert!(snap.orientation.rotate(Vec3::Y).z > 0.0);
                assert!(snap.wheels[1].travel > snap.wheels[0].travel);
                assert!(snap.wheels[0].steer > 0.0 && snap.wheels[1].steer > 0.0);
            }
        }
        // Spin: integrated from the wheel speed (25 m/s on ~0.27 m).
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
        // A reset (time going back) holds the angle.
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
            // Wishbone legs: inner ends fixed, outer ends rise with the
            // wheel, lengths kept within the side view's fore-aft motion
            // of the upright (~1 mm; the front-view linkage is exact).
            for (r, b) in rest.links.iter().zip(&bump.links).filter(|(l, _)| l.part == Part::Arm).take(4) {
                assert!(close(r.b, b.b, 1e-12), "pivot moved");
                assert!(b.a.z - r.a.z > 0.03, "ball joint rises");
                let stretch = ((r.b - r.a).length() - (b.b - b.a).length()).abs();
                assert!(stretch < 2e-3, "corner {i}: arm stretched {stretch}");
            }
            // The damper shortens in bump.
            let len = |p: &CornerParts| (p.spring.1 - p.spring.0).length();
            assert!(len(&bump) < len(&rest) - 0.005, "corner {i}: damper {} -> {}", len(&rest), len(&bump));
            for p in [&rest, &bump] {
                assert!(p.links.iter().all(|l| l.a.x.is_finite() && l.b.z.is_finite() && l.radius > 0.0));
            }
        }
        // The pushrod keeps its length (in the front view, where the rocker
        // turns) as the wheel moves.
        let rod = |travel: f64| {
            let mut w = [WheelState::default(); 4];
            w[0].travel = travel;
            let p = m.corner_parts(0, &w);
            let l = p.links.iter().find(|l| l.part == Part::Rod).unwrap();
            (l.b.y - l.a.y).hypot(l.b.z - l.a.z)
        };
        for travel in [0.04, -0.03] {
            assert!((rod(travel) - rod(0.0)).abs() < 1e-9, "pushrod {} -> {}", rod(0.0), rod(travel));
        }
    }

    /// The full car at rest as it is drawn (body, wheels, suspension), in
    /// one mesh, and its triangles counting the springs.
    fn assembled_full(m: &CarModel) -> (Mesh, usize) {
        let p = parts(m);
        let mut car = Mesh::new();
        for b in p.body() {
            car.append(b);
        }
        for corner in 0..4 {
            let t = m.wheel_pose(corner, &WheelState::default());
            for part in [&p.tires[corner / 2], &p.rims[corner / 2], &p.spokes[corner / 2]] {
                car.append(&part.clone().transformed(t.rotation, t.translation));
            }
        }
        car.append(&suspension_at_rest(m, FULL));
        // The driver's arms, and the steering wheel another car's driver
        // holds.
        car.append(&crate::arms::merged(0.0, crate::arms::FULL));
        car.append(&steering_wheel(48, 8));
        let springs = 2 * (p.springs[0].triangle_count() + p.springs[1].triangle_count());
        let triangles = car.triangle_count() + springs;
        (car, triangles)
    }

    /// The coarser levels are closed and outward like every part, keep the
    /// car's outline to a centimetre or two, and cost a small share of the
    /// full car's triangles.
    #[test]
    fn levels_of_detail_keep_the_shape_for_a_fraction_of_the_triangles() {
        let m = model();
        let lod = lod_parts(&m);
        let pieces = [
            ("mid paint", &lod.mid_paint),
            ("mid helmet", &lod.mid_helmet),
            ("mid rest", &lod.mid_rest),
            ("mid front wheel", &lod.mid_wheels[0]),
            ("mid rear wheel", &lod.mid_wheels[1]),
            ("far paint", &lod.far_paint),
            ("far", &lod.far),
        ];
        for (name, mesh) in pieces {
            assert!(mesh.signed_volume() > 0.0, "{name} inside out");
            assert!(mesh.min_normal_agreement() > 0.0, "{name}: a normal points inwards");
            assert!(mesh.max_normal_length_error() < 1e-5, "{name}: normals not unit");
            assert_eq!(mesh.degenerate_triangles(), 0, "{name}: degenerate triangles");
            assert_eq!(mesh.open_edges(), 0, "{name}: not closed");
        }
        let (full, full_tris) = assembled_full(&m);
        let mut mid = lod.mid_paint.clone();
        for piece in [&lod.mid_helmet, &lod.mid_rest] {
            mid.append(piece);
        }
        for corner in 0..4 {
            let t = m.wheel_pose(corner, &WheelState::default());
            mid.append(&lod.mid_wheels[corner / 2].clone().transformed(t.rotation, t.translation));
        }
        let mut far = lod.far_paint.clone();
        far.append(&lod.far);
        let (mid_tris, far_tris) = (mid.triangle_count(), far.triangle_count());
        eprintln!(
            "triangles: full {full_tris}, mid {mid_tris}, far {far_tris}; of which arms {} / {}, steering wheel {} / {}, visor {} / {}",
            crate::arms::merged(0.0, crate::arms::FULL).triangle_count(),
            crate::arms::merged(0.0, crate::arms::MID).triangle_count(),
            steering_wheel(48, 8).triangle_count(),
            steering_wheel(16, 6).triangle_count(),
            parts_at(&m, FULL).visor.triangle_count(),
            parts_at(&m, MID).visor.triangle_count()
        );
        assert!(4 * mid_tris < full_tris, "mid {mid_tris} of {full_tris}");
        assert!(12 * far_tris < full_tris, "far {far_tris} of {full_tris}");
        let (lo, hi) = full.bounds();
        for (name, mesh) in [("mid", &mid), ("far", &far)] {
            let (l, h) = mesh.bounds();
            assert!(close(l, lo, 0.03) && close(h, hi, 0.03), "{name}: {l:?} .. {h:?} vs {lo:?} .. {hi:?}");
        }
        // The paint takes the livery's colours (its own are white, but for
        // the helmet's dark visor band), the tires near black.
        for paint in [&lod.mid_paint, &lod.mid_helmet, &lod.far_paint] {
            let white = paint.vertices.iter().filter(|v| v.color == [1.0; 3]).count();
            assert!(white > paint.vertices.len() / 2);
        }
        assert!(lod.mid_wheels[0].vertices.iter().any(|v| v.color == RUBBER.base_color));
    }

    /// Every material is physically sane (albedo and roughness in range,
    /// metals metallic, only lamps lit) and each part is made of what it
    /// should be: a woven carbon seat with its weave mapped over it, brushed
    /// steel links, a smoked visor standing proud of the helmet's front only
    /// (round the eye, so the cockpit view looks out through it), a tread
    /// scrubbed lighter than the sidewalls, a rain light dark until it is
    /// lit red.
    #[test]
    fn materials_suit_the_parts() {
        use apex_render::Detail;
        let all = BODY_MATERIALS.iter().chain(&[RUBBER, ALLOY, RIM, ARM, JOINT, SPRING, DAMPER, ROD, DISC, SLEEVE_AND_GLOVE, MIRROR_GLASS, MID_REST, MID_WHEEL, FAR_CAR]);
        for m in all {
            assert!(m.base_color.iter().all(|c| (0.0..=1.0).contains(c)) && (0.0..=1.0).contains(&m.roughness), "{m:?}");
            assert!(m.metallic == 0.0 || m.metallic == 1.0, "{m:?}");
            assert_eq!(m.emissive, [0.0; 3], "{m:?}");
        }
        for metal in [FRAME, CASTING, EXHAUST, ALLOY, RIM, ARM, JOINT, ROD, DISC] {
            assert_eq!(metal.metallic, 1.0);
        }
        // The links brushed along their length (the unit tube's z).
        assert!(material(Part::Arm).detail == Detail::Brushed && material(Part::Upright) == ARM);
        // The rim turned round the wheel's axis (its y), the disc round
        // its link's (z).
        assert!(RIM.detail == Detail::Turned && RIM.detail_params[1] == GrainAxis::Y as u8 as f32);
        assert!(material(Part::Disc).detail == Detail::Turned && DISC.detail_params[1] == 0.0);
        const { assert!(PAINT.clearcoat == 1.0 && HELMET_PAINT.clearcoat == 1.0) };
        assert!(paint_material(0).clearcoat == 1.0 && paint_material(3).detail == Detail::Textured && paint_material(3).detail_params[0] == 3.0);
        assert!(SEAT.detail == Detail::Carbon && SEAT.clearcoat == 1.0 && SEAT.base_color[0] < 0.1);
        const { assert!(VISOR.roughness < 0.1 && VISOR.base_color[0] < 0.03 && VISOR.metallic == 0.0) };
        const { assert!(RUBBER.base_color[0] < 0.05 && RUBBER.roughness > 0.6 && TREAD[0] > 1.0) };
        assert!(LAMP.emissive == [0.0; 3] && LAMP_LIT.emissive[0] > 1.0 && LAMP_LIT.emissive[0] > 20.0 * LAMP_LIT.emissive[1]);

        let m = model();
        let p = parts(&m);
        // The seat's weave: uv over each face, spanning the seat [m].
        let (ulo, uhi) = p.seat.vertices.iter().fold((f32::MAX, f32::MIN), |(lo, hi), v| (lo.min(v.uv[0]), hi.max(v.uv[0])));
        assert!(uhi - ulo > 0.3, "seat uv {ulo} .. {uhi}");
        // The visor: out of the helmet only ahead of its centre, round the
        // eye.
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
        // The tires up close take their colours from the texture (white
        // vertices), the merged wheels further off keep the tread lighter
        // than the sidewalls in theirs.
        assert!(p.tires[0].vertices.iter().all(|v| v.color == [1.0; 3]));
        let mid_wheel = &lod_parts(&m).mid_wheels[0];
        let tread = RUBBER.base_color.map(|c| c * TREAD[0]);
        assert!(mid_wheel.vertices.iter().any(|v| (v.color[0] - tread[0]).abs() < 1e-6));
    }

    /// The painted parts fit the atlas finely enough, each in its own
    /// rectangle, every level of detail inside it; and the paint printed
    /// there is where the livery puts it: the stripe along the nose's top,
    /// a white roundel with its dark digits on each sidepod, the maker's
    /// name on the tires, a tread lighter than the sidewalls.
    #[test]
    fn the_livery_is_printed_where_it_belongs() {
        let m = model();
        let layout = skin_layout(&m);
        assert_eq!(layout.size, SKIN_SIZE);
        assert!(layout.density > 380.0, "{} texels per metre", layout.density);
        for seg in [FULL, MID, FAR] {
            for (k, (panel, mesh)) in panel_meshes(&m, seg).iter().enumerate() {
                let r = layout.regions[k];
                let mapped = layout.map(k, mesh);
                for v in &mapped.vertices {
                    let (x, y) = (f64::from(v.uv[0]) * SKIN_SIZE as f64, f64::from(v.uv[1]) * SKIN_SIZE as f64);
                    let inside = x >= r.x as f64 && x <= (r.x + r.w) as f64 && y >= r.y as f64 && y <= (r.y + r.h) as f64;
                    assert!(inside, "{panel:?}: uv {:?} outside its rectangle {r:?}", v.uv);
                }
            }
        }
        let numbers = [7];
        let t = skin_textures(&m, &numbers);
        assert_eq!((t.color.len(), t.orm.len(), t.normal.len()), (1, 1, 1));
        t.check().unwrap();
        let panels = panel_meshes(&m, FULL);
        let mapped: Vec<Mesh> = panels.iter().enumerate().map(|(k, (_, mesh))| layout.map(k, mesh)).collect();
        let parts: Vec<(usize, &Mesh)> = mapped.iter().enumerate().collect();
        let bake = skin::bake(&layout, &parts);
        // The colour of the texel of `part` showing the point nearest `p`.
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
        let livery = Livery::of(7);
        let srgb = |c: [f32; 3]| c.map(|v| (255.0 * v.powf(1.0 / 2.2)) as i32);
        let near = |got: [u8; 4], want: [f32; 3]| (0..3).all(|i| (i32::from(got[i]) - srgb(want)[i]).abs() < 25);
        // The nose (part 0): its top at x 1.6 is the stripe, its side the
        // body.
        let nose_top = Vec3::new(1.6, 0.0, loft_top(&NOSE, 1.6, 0.0));
        assert!(near(texel(0, nose_top), livery.stripe), "nose top {:?}", texel(0, nose_top));
        let s = section_at(&NOSE, 1.8);
        let nose_side = Vec3::new(1.8, s.half_width, 0.5 * (s.top + s.bottom));
        assert!(near(texel(0, nose_side), livery.body), "nose side {:?}", texel(0, nose_side));
        // The left sidepod: the roundel round its number, the digit's
        // stroke dark.
        let left_pod = panels.iter().position(|(panel, mesh)| *panel == Panel::Sidepod && mesh.vertices[0].position[1] > 0.0).unwrap();
        let (pod, ..) = NumberPanel::Side(1.0).place(0.0, 0.085, 0.0);
        let rim = texel(left_pod, pod);
        assert!(rim.iter().take(3).all(|&c| c > 200), "roundel {rim:?}");
        let ink = (0..60)
            .map(|k| NumberPanel::Side(1.0).place(-0.05 + 0.1 * f64::from(k) / 60.0, 0.0, 0.0).0)
            .filter(|&q| texel(left_pod, q).iter().take(3).all(|&c| c < 40))
            .count();
        assert!(ink > 2, "no digit across the roundel's middle");
        // The front tire (the second last part): lettering on the sidewall
        // round the top (light), tread darker but lighter than the sidewall.
        let tire = &m.tires[0];
        let front = panels.len() - 2;
        let rt = tire.rim_radius + 0.55 * (tire.outer_radius - tire.rim_radius);
        let side_y = 0.5 * 0.84 * tire.width + 0.01;
        let letters = (0..80)
            .map(|k| f64::from(k) / 80.0 * 0.16 - 0.08)
            .filter(|&a| texel(front, Vec3::new(-rt * a.sin(), side_y, rt * a.cos())).iter().take(3).all(|&c| c > 120))
            .count();
        assert!(letters > 3, "no lettering round the top of the sidewall");
        let tread = texel(front, Vec3::new(0.0, 0.0, tire.outer_radius));
        let wall = texel(front, Vec3::new(0.0, side_y, tire.rim_radius + 0.02));
        assert!(tread[0] > wall[0] && tread[0] < 80, "tread {tread:?}, sidewall {wall:?}");
    }

    #[test]
    fn level_of_detail_follows_the_size_on_screen() {
        let r = REFERENCE_PIXELS_PER_RADIAN;
        assert_eq!(Lod::pick(5.0, r, 1.0), Lod::Full);
        assert_eq!(Lod::pick(30.0, r, 1.0), Lod::Mid);
        assert_eq!(Lod::pick(200.0, r, 1.0), Lod::Far);
        // Never finer further away.
        let mut last = Lod::Full;
        for k in 0..400 {
            let l = Lod::pick(f64::from(k) * 0.5, r, 1.0);
            assert!(l >= last, "{k}");
            last = l;
        }
        // Twice the pixels per radian (the triple screens' centre screen is
        // about that): the same level twice as far; a lower preset's detail
        // halves the distances.
        assert_eq!(Lod::pick(25.0, 2.0 * r, 1.0), Lod::Full);
        assert_eq!(Lod::pick(100.0, 2.0 * r, 1.0), Lod::Mid);
        assert_eq!(Lod::pick(10.0, r, 0.5), Lod::Mid);
    }

    /// GPU check of the levels: another car seen from 25 m in full and as
    /// [`Lod::Mid`], and from 80 m in full and as [`Lod::Far`], through a
    /// lens that makes it fill a third of the picture: the same pixels
    /// covered, the same colour on average. Needs a Direct3D 12 device and
    /// a desktop; without them it passes.
    #[test]
    fn levels_of_detail_look_alike_on_the_gpu() {
        let _gpu = apex_platform::gpu_lock::for_test();
        use apex_platform::window::Window;
        use apex_render::{Camera, Overlay, RenderOptions, Scene};
        let (w, h) = (320u32, 200u32);
        let mut window = match Window::new("apex car lod test", w, h) {
            Ok(w) => w,
            Err(e) => return eprintln!("skipped: no window ({e})"),
        };
        let options = RenderOptions { msaa_samples: 4, auto_exposure: false, ambient_occlusion: false, ..RenderOptions::default() };
        let mut renderer = match Renderer::new(window.hwnd(), w, h, &options) {
            Ok(r) => r,
            Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
        };
        window.pump();
        let model = model();
        let car = CarMeshes::new(&mut renderer, model.clone(), 1).unwrap();
        let mut snap = Snapshot { position: Vec3::new(2500.0, -1800.0, model.cg_height - 0.05), ..Default::default() };
        snap.wheels[0].steer = 0.2;
        snap.wheels[1].steer = 0.18;
        let overlay = Overlay::new();
        let mut shoot = |meshes: &[MeshInstance], distance: f64| {
            // From ahead and to the left, 15 deg above.
            let (yaw, up) = (0.6f64, 0.26f64);
            let dir = Vec3::new(yaw.cos() * up.cos(), yaw.sin() * up.cos(), up.sin());
            let orientation = Quat::from_axis_angle(Vec3::Z, yaw + PI) * Quat::from_axis_angle(Vec3::Y, up);
            let camera = Camera { position: snap.position + dir * distance, orientation, vertical_fov: 2.0 * (2.4 / distance).atan() };
            let scene = Scene { camera, boxes: &[], meshes, paved_ground: true, screens: &[], overlay: &overlay, shadow_focus: Some(snap.position), effects: Default::default() };
            renderer.request_screenshot();
            renderer.render(&scene).unwrap();
            renderer.take_screenshot().unwrap().expect("no screenshot")
        };
        for (lod, distance) in [(Lod::Mid, 25.0), (Lod::Far, 80.0)] {
            let (mut full, mut coarse) = (Vec::new(), Vec::new());
            car.instances_at(&snap, 1.0 / 240.0, Lod::Full, false, &mut full);
            car.instances_at(&snap, 1.0 / 240.0, lod, false, &mut coarse);
            assert!(full.len() > 100, "{} draws in full", full.len());
            assert_eq!(coarse.len(), if lod == Lod::Mid { 7 } else { 2 });
            let empty = shoot(&[], distance);
            let (a, b) = (shoot(&full, distance), shoot(&coarse, distance));
            // Pixels the car (or its shadow) changes, and their mean colour.
            let covered = |shot: &apex_render::Screenshot| -> (usize, [f64; 3]) {
                let mut n = 0;
                let mut sum = [0.0; 3];
                for i in (0..shot.rgba.len()).step_by(4) {
                    if (0..3).any(|k| shot.rgba[i + k].abs_diff(empty.rgba[i + k]) > 12) {
                        n += 1;
                        for (k, total) in sum.iter_mut().enumerate() {
                            *total += f64::from(shot.rgba[i + k]);
                        }
                    }
                }
                (n, sum.map(|s| s / n.max(1) as f64))
            };
            let ((na, ca), (nb, cb)) = (covered(&a), covered(&b));
            eprintln!("{lod:?} at {distance} m: full covers {na} px, mean {ca:.0?}; coarse {nb} px, mean {cb:.0?}");
            assert!(na > 3000, "the car fills the picture: {na} px");
            let ratio = nb as f64 / na as f64;
            assert!((0.93..1.07).contains(&ratio), "{lod:?}: covers {nb} px vs {na} in full");
            for k in 0..3 {
                assert!((ca[k] - cb[k]).abs() < 12.0, "{lod:?}: mean colour {cb:?} vs {ca:?} in full");
            }
        }
    }

    /// GPU smoke test: the whole car drawn from a three-quarter view, far
    /// from the origin: paint, tires and the stripe where they should be.
    /// Needs a Direct3D 12 device and a desktop; without them it passes.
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
        // A car replaced by another leaves nothing behind (the front end
        // swaps cars in one renderer).
        let first = CarMeshes::new(&mut renderer, model.clone(), 1).unwrap();
        let ids = first.mesh_ids();
        let held = renderer.resources();
        assert_eq!(held.meshes, ids.len(), "mesh_ids lists every mesh the car uploaded");
        renderer.remove_meshes(&ids).unwrap();
        assert_eq!((renderer.resources().meshes, renderer.resources().mesh_bytes), (0, 0));
        let car = CarMeshes::new(&mut renderer, model.clone(), 1).unwrap();
        assert_eq!(renderer.resources(), held, "the same slots reused");
        let mut snap = Snapshot { position: Vec3::new(2500.0, -1800.0, 30.0 + model.cg_height), ..Default::default() };
        snap.wheels[0].steer = 0.3;
        snap.wheels[1].steer = 0.25;
        let mut meshes = Vec::new();
        car.instances(&snap, 1.0 / 240.0, &mut meshes);
        // Looking straight down at the car from 4 m.
        let height = 4.0;
        let camera = Camera {
            position: snap.position + Vec3::new(0.0, 0.0, height),
            orientation: Quat::from_axis_angle(Vec3::Y, FRAC_PI_2),
            vertical_fov: 0.9,
        };
        let overlay = Overlay::new();
        renderer.request_screenshot();
        renderer
            .render(&Scene { camera, boxes: &[], meshes: &meshes, paved_ground: true, screens: &[], overlay: &overlay, shadow_focus: None, effects: Default::default() })
            .unwrap();
        let shot = renderer.take_screenshot().unwrap().expect("no screenshot");
        // A point (x, y, z) of the car (ground frame) in the picture: the
        // image's up is the car's +x, its right is -y.
        let px = |x: f64, y: f64, z: f64| {
            let scale = 100.0 / (0.45f64.tan() * (height + model.cg_height - z));
            let (u, v) = (160.0 - y * scale, 100.0 - x * scale);
            let i = ((v.round() as u32 * shot.width + u.round() as u32) * 4) as usize;
            [shot.rgba[i], shot.rgba[i + 1], shot.rgba[i + 2]]
        };
        // Nose top beside the stripe: blue paint.
        let paint = px(1.2, 0.15, 0.42);
        assert!(paint[2] > paint[0] + 20 && paint[2] > paint[1], "paint {paint:?}");
        // The stripe on the nose centreline: light.
        let stripe = px(1.2, 0.0, 0.43);
        assert!(stripe.iter().all(|&c| c > 120), "stripe {stripe:?}");
        // Rear tire tread from above: near black.
        let tire = px(model.axle_x[1], 0.5 * model.track[1], 2.0 * model.radius[1]);
        assert!(tire.iter().all(|&c| c < 70), "tire {tire:?}");
        // Helmet in the cockpit.
        let (hc, hr) = HELMET;
        let helmet = px(hc.x, 0.0, hc.z + hr);
        // Yellow: the sunlit paint is bright enough that the tone curve
        // lifts its blue a little, and the clearcoat reflects the sky, so
        // blue is measured against red rather than a fixed level.
        assert!(helmet[0] > 150 && i32::from(helmet[2]) < i32::from(helmet[0]) - 70, "helmet {helmet:?}");
    }

    // ------------------------------------------- cars drawn from a model

    /// A car the sim draws from its Blender model (APE-192, APE-267), and
    /// where its driver should be.
    struct ModelCar {
        file: &'static str,
        /// The eye's height above the ground [m] and how far left of the
        /// centreline (0: a single-seater; left-hand drive: positive).
        eye_z: std::ops::Range<f64>,
        eye_y: std::ops::Range<f64>,
        /// Which way the column runs from the rim, forwards: up (a
        /// single-seater's, towards the nose) or down (a road car's, into
        /// the footwell).
        column_up: bool,
        /// A closed car: glass windows, its body over the wheels.
        closed: bool,
    }

    const MODEL_CARS: [ModelCar; 2] = [
        ModelCar { file: "cars/av21.toml", eye_z: 0.7..1.0, eye_y: -0.01..0.01, column_up: true, closed: false },
        ModelCar { file: "cars/golf_gti_mk7.toml", eye_z: 1.05..1.25, eye_y: 0.30..0.45, column_up: false, closed: true },
    ];

    fn model_car(file: &str) -> (CarDefinition, CarModel, VisualModel) {
        let d = CarDefinition::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data"), file).unwrap();
        let m = CarModel::new(&d);
        let v = VisualModel::load(m.visual.as_deref().unwrap_or_else(|| panic!("{file} names its model"))).unwrap();
        (d, m, v)
    }

    fn vec3_of(v: [f32; 3]) -> Vec3 {
        Vec3::new(f64::from(v[0]), f64::from(v[1]), f64::from(v[2]))
    }

    fn pieces_mesh(pieces: &[Piece]) -> Mesh {
        let mut all = Mesh::new();
        for p in pieces {
            all.append(&p.mesh);
        }
        all
    }

    /// Every part is there, nothing in the file goes undrawn, each level
    /// is a fraction of the one before, the normals face the way the
    /// triangles wind, and the images are the car's size.
    #[test]
    fn each_model_has_every_part_within_its_budget() {
        for car in &MODEL_CARS {
            let (_, _, v) = model_car(car.file);
            let file = car.file;
            assert!(v.warnings.is_empty(), "{file}: {:?}", v.warnings);
            let (body, wheels) = (v.body.as_ref().unwrap(), v.wheels.as_ref().unwrap());
            assert!(v.steering_wheel.is_some() && v.mirrors.is_some() && v.eye.is_some(), "{file}");
            let [full, mid, far] = v.triangles();
            eprintln!("{file} model triangles: full {full}, mid {mid}, far {far}");
            assert!(full < 100_000, "{file}: full {full}");
            assert!(4 * mid < full && 4 * far < mid, "{file}: {full} / {mid} / {far}");
            for (name, pieces) in [("body", &body[0]), ("body mid", &body[1]), ("body far", &body[2]), ("front wheel", &wheels[0][0]), ("rear wheel", &wheels[0][1])] {
                let m = pieces_mesh(pieces);
                assert!(m.triangle_count() > 0, "{file} {name}: empty");
                assert!(m.max_normal_length_error() < 1e-3, "{file} {name}: normals not unit");
                // Smoothed normals lean off their faces at creases, but never
                // past square to them, but on slivers the reduction leaves
                // (whose own normals are noise): a few mm^2 in all.
                let v3 = |i: u32| vec3_of(m.vertices[i as usize].position);
                let mut against = 0.0;
                for t in m.indices.as_chunks::<3>().0 {
                    let c = (v3(t[1]) - v3(t[0])).cross(v3(t[2]) - v3(t[0]));
                    let Some(n) = c.try_normalize() else { continue };
                    if t.iter().any(|&i| vec3_of(m.vertices[i as usize].normal).dot(n) < -0.1) {
                        against += 0.5 * c.length();
                    }
                }
                assert!(against < 1e-4, "{file} {name}: {against} m^2 with a normal against its triangle's winding");
            }
            assert_eq!(v.textures.size, SKIN_SIZE);
            assert!(v.textures.check().is_ok(), "{file}");
            assert!(!v.textures.color.is_empty() && !v.textures.orm.is_empty() && !v.textures.normal.is_empty(), "{file}");
        }
    }

    /// The wheels are the car file's tires on their rims, and the body is
    /// clear of them at full lock either way, in bump and droop.
    #[test]
    fn each_model_fits_its_wheels() {
        for car in &MODEL_CARS {
            let (d, m, v) = model_car(car.file);
            let file = car.file;
            let wheels = v.wheels.as_ref().unwrap();
            for axle in 0..2 {
                let w = pieces_mesh(&wheels[0][axle]);
                let (lo, hi) = w.bounds();
                let radius = w.vertices.iter().map(|p| f64::from(p.position[0]).hypot(f64::from(p.position[2]))).fold(0.0, f64::max);
                let tire = &m.tires[axle];
                assert!((radius - tire.outer_radius).abs() < 0.01, "{file} axle {axle}: radius {radius} vs the tire's {}", tire.outer_radius);
                assert!(hi.y - lo.y > 0.8 * tire.width && hi.y - lo.y < 1.3 * tire.width, "{file} axle {axle}: {} wide vs {}", hi.y - lo.y, tire.width);
            }
            let lock = d.params.steering.max_wheel_angle_deg.to_radians();
            let body = pieces_mesh(&v.body.as_ref().unwrap()[0]);
            let mut hits = Vec::new();
            for p in &body.vertices {
                let q = vec3_of(p.position);
                for i in 0..4 {
                    let a = i / 2;
                    let steers: &[f64] = if a == 0 { &[0.0, lock, -lock] } else { &[0.0] };
                    for &steer in steers {
                        for travel in [-0.03, 0.0, 0.03] {
                            // The rubber: the tread and the sidewalls' outer
                            // half, across the tire (the suspension reaches
                            // into the rim).
                            let local = m.wheel_pose(i, &wheel(travel, 0.0, steer, 0.0)).inverse_transform_point(q);
                            let r = local.x.hypot(local.z);
                            if r > m.tires[a].outer_radius - 0.06 && r < m.tires[a].outer_radius + 0.005 && local.y.abs() < 0.5 * m.tires[a].width {
                                hits.push((q, i, steer, travel));
                            }
                        }
                    }
                }
            }
            assert!(hits.is_empty(), "{file}: {} body vertices in a tire, first {:?}", hits.len(), hits.first());
        }
    }

    /// A closed car's body covers its wheels: as wide as the tires' outer
    /// faces, longer than the wheelbase and the tires, over each tire's top.
    #[test]
    fn a_closed_model_covers_its_wheels() {
        for car in MODEL_CARS.iter().filter(|c| c.closed) {
            let (_, m, v) = model_car(car.file);
            let file = car.file;
            let body = pieces_mesh(&v.body.as_ref().unwrap()[0]);
            let (lo, hi) = body.bounds();
            for a in 0..2 {
                let outer = 0.5 * (m.track[a] + m.tires[a].width);
                assert!(hi.y > outer && -lo.y > outer, "{file}: body {:.3} .. {:.3} across, tires to {outer:.3}", lo.y, hi.y);
                // Straight up from the tire's top: the body (the wheel well's
                // roof) within 15 cm.
                for side in [1.0, -1.0] {
                    let top = Vec3::new(m.axle_x[a], side * 0.5 * m.track[a], m.radius[a] + m.tires[a].outer_radius);
                    let hit = body.indices.as_chunks::<3>().0.iter().filter_map(|t| {
                        let [p, q, r] = t.map(|i| vec3_of(body.vertices[i as usize].position));
                        ray_up(top, p, q, r)
                    });
                    let over = hit.fold(f64::INFINITY, f64::min);
                    assert!(over < 0.15, "{file}: nothing over the tire at axle {a}, side {side} ({over} m)");
                }
            }
            assert!(hi.x > m.axle_x[0] + m.tires[0].outer_radius + 0.3 && lo.x < m.axle_x[1] - m.tires[1].outer_radius - 0.3, "{file}: {:.2} .. {:.2} long", lo.x, hi.x);
        }
    }

    /// How far straight up from `o` the ray meets the triangle `p q r`
    /// (Moller-Trumbore), if it does.
    fn ray_up(o: Vec3, p: Vec3, q: Vec3, r: Vec3) -> Option<f64> {
        let (e1, e2) = (q - p, r - p);
        let h = Vec3::Z.cross(e2);
        let det = e1.dot(h);
        if det.abs() < 1e-12 {
            return None;
        }
        let s = o - p;
        let u = s.dot(h) / det;
        let k = s.cross(e1);
        let v = Vec3::Z.dot(k) / det;
        let t = e2.dot(k) / det;
        (u >= 0.0 && v >= 0.0 && u + v <= 1.0 && t > 0.0).then_some(t)
    }

    /// The model's materials mean what the sim needs: the paint is
    /// lacquered, the rain light is dark until lit, the mirrors are glass,
    /// a closed car's windows are see-through glass, and every textured
    /// material names layers that are there.
    #[test]
    fn each_model_materials_suit_the_parts() {
        for car in &MODEL_CARS {
            let (_, _, v) = model_car(car.file);
            let file = car.file;
            for (level, body) in v.body.as_ref().unwrap().iter().enumerate() {
                let plain: Vec<Material> = body.iter().filter_map(|p| if let Shading::Plain(m) = p.shading { Some(m) } else { None }).collect();
                assert!(plain.iter().any(|m| m.clearcoat > 0.5 && m.detail == apex_render::Detail::Textured), "{file}: no lacquered paint");
                assert!(plain.iter().any(|m| m.clearcoat == 0.0 && m.detail == apex_render::Detail::Textured), "{file}: no bare parts");
                if car.closed {
                    assert!(plain.iter().any(|m| m.detail == apex_render::Detail::Glass), "{file} level {level}: no window glass");
                }
                // The rain light shows at every distance.
                let lamp = body.iter().find_map(|p| if let Shading::RainLight { unlit, lit } = p.shading { Some((unlit, lit)) } else { None });
                let (unlit, lit) = lamp.unwrap_or_else(|| panic!("{file} level {level}: no rain light"));
                assert!(unlit.emissive == [0.0; 3] && lit.emissive[0] > 1.0 && lit.emissive[0] > 10.0 * lit.emissive[1], "{file}: rain light {lit:?}");
            }
            assert!(v.mirror_glass.iter().all(|p| p.shading == Shading::Mirror) && !v.mirror_glass.is_empty(), "{file}");
            for p in v.body.iter().flatten().flatten().chain(v.wheels.iter().flatten().flatten().flatten()) {
                let mats = match p.shading {
                    Shading::Plain(m) => vec![m],
                    Shading::RainLight { unlit, lit } => vec![unlit, lit],
                    Shading::Mirror => vec![],
                };
                for m in mats.iter().filter(|m| m.detail == apex_render::Detail::Textured) {
                    let [c, o, n] = m.detail_params;
                    assert!(c < v.textures.color.len() as f32 && o < v.textures.orm.len() as f32 && n < v.textures.normal.len() as f32, "{file}: {m:?}");
                }
            }
        }
    }

    /// The mirrors face the eye and look back past the car's flanks, the
    /// eye is in the cockpit, and the steering wheel is in front of it.
    #[test]
    fn each_model_driver_sees_out() {
        for car in &MODEL_CARS {
            let (_, m, v) = model_car(car.file);
            let file = car.file;
            let eye = v.eye.unwrap();
            assert!(eye.x > m.axle_x[1] && eye.x < m.axle_x[0] && car.eye_y.contains(&eye.y) && car.eye_z.contains(&eye.z), "{file}: eye {eye:?}");
            let (pivot, _) = v.steering_wheel.as_ref().unwrap();
            let ahead = pivot.translation - eye;
            assert!(ahead.x > 0.25 && ahead.x < 0.6 && ahead.y.abs() < 0.01 && ahead.z < 0.0, "{file}: steering wheel {ahead:?} from the eye");
            let column = pivot.rotation.rotate(Vec3::X);
            let rises = if car.column_up { column.z > 0.1 } else { column.z < -0.1 };
            assert!(column.x > 0.8 && rises, "{file}: column {column:?}");
            for (k, face) in v.mirrors.unwrap().iter().enumerate() {
                let side = if k == 0 { 1.0 } else { -1.0 };
                assert!(face.centre.y * side > 0.3, "{file}: mirror {k} at {:?}", face.centre);
                let n = face.normal();
                assert!(n.dot((eye - face.centre).try_normalize().unwrap()) > 0.5, "{file}: mirror {k} faces away from the eye");
                // What the eye sees in it: back along the car, a little out.
                let to_glass = (face.centre - eye).try_normalize().unwrap();
                let seen = to_glass - n * (2.0 * to_glass.dot(n));
                assert!(seen.x < -0.9 && seen.y * side > 0.0, "{file}: mirror {k} shows {seen:?}");
                assert!(face.half.0 > 0.05 && face.half.1 > 0.02, "{file}: mirror {k} {:?}", face.half);
            }
        }
    }

    /// GPU: each car drawn from its model, its coarser levels covering the
    /// same pixels in the same colours as the full one. Needs a Direct3D 12
    /// device and a desktop; without them it passes.
    #[test]
    fn each_model_renders_on_the_gpu() {
        use apex_platform::window::Window;
        use apex_render::{Camera, Overlay, RenderOptions, Scene};
        let (w, h) = (320u32, 200u32);
        let mut window = match Window::new("apex car model test", w, h) {
            Ok(w) => w,
            Err(e) => return eprintln!("skipped: no window ({e})"),
        };
        let options = RenderOptions { msaa_samples: 4, auto_exposure: false, ambient_occlusion: false, ..RenderOptions::default() };
        let mut renderer = match Renderer::new(window.hwnd(), w, h, &options) {
            Ok(r) => r,
            Err(e) => return eprintln!("skipped: no Direct3D 12 device ({e})"),
        };
        window.pump();
        for car_file in MODEL_CARS.map(|c| c.file) {
            let (_, model, _) = model_car(car_file);
            let first = CarMeshes::new(&mut renderer, model.clone(), 1).unwrap();
            let ids = first.mesh_ids();
            assert_eq!(renderer.resources().meshes, ids.len(), "{car_file}: mesh_ids lists every mesh the car uploaded");
            renderer.remove_meshes(&ids).unwrap();
            let car = CarMeshes::new(&mut renderer, model.clone(), 1).unwrap();
            assert!(!car.draws_cockpit());
            let mut snap = Snapshot { position: Vec3::new(2500.0, -1800.0, model.cg_height - 0.05), ..Default::default() };
            snap.wheels[0].steer = 0.2;
            snap.wheels[1].steer = 0.18;
            let overlay = Overlay::new();
            let mut shoot = |meshes: &[MeshInstance], distance: f64| {
                let (yaw, up) = (0.6f64, 0.26f64);
                let dir = Vec3::new(yaw.cos() * up.cos(), yaw.sin() * up.cos(), up.sin());
                let orientation = Quat::from_axis_angle(Vec3::Z, yaw + PI) * Quat::from_axis_angle(Vec3::Y, up);
                let camera = Camera { position: snap.position + dir * distance, orientation, vertical_fov: 2.0 * (2.9 / distance).atan() };
                let scene = Scene { camera, boxes: &[], meshes, paved_ground: true, screens: &[], overlay: &overlay, shadow_focus: Some(snap.position), effects: Default::default() };
                renderer.request_screenshot();
                renderer.render(&scene).unwrap();
                renderer.take_screenshot().unwrap().expect("no screenshot")
            };
            for (lod, distance) in [(Lod::Mid, 25.0), (Lod::Far, 80.0)] {
                let (mut full, mut coarse) = (Vec::new(), Vec::new());
                car.instances_at(&snap, 1.0 / 240.0, Lod::Full, false, &mut full);
                car.instances_at(&snap, 1.0 / 240.0, lod, false, &mut coarse);
                let empty = shoot(&[], distance);
                let (a, b) = (shoot(&full, distance), shoot(&coarse, distance));
                let covered = |shot: &apex_render::Screenshot| -> (usize, [f64; 3]) {
                    let mut n = 0;
                    let mut sum = [0.0; 3];
                    for i in (0..shot.rgba.len()).step_by(4) {
                        if (0..3).any(|k| shot.rgba[i + k].abs_diff(empty.rgba[i + k]) > 12) {
                            n += 1;
                            for (k, total) in sum.iter_mut().enumerate() {
                                *total += f64::from(shot.rgba[i + k]);
                            }
                        }
                    }
                    (n, sum.map(|s| s / n.max(1) as f64))
                };
                let ((na, ca), (nb, cb)) = (covered(&a), covered(&b));
                eprintln!("{car_file} model {lod:?} at {distance} m: {} draws in full cover {na} px, mean {ca:.0?}; {} coarse {nb} px, mean {cb:.0?}", full.len(), coarse.len());
                assert!(na > 3000, "{car_file}: the car fills the picture: {na} px");
                let ratio = nb as f64 / na as f64;
                assert!((0.93..1.07).contains(&ratio), "{car_file} {lod:?}: covers {nb} px vs {na} in full");
                for k in 0..3 {
                    assert!((ca[k] - cb[k]).abs() < 12.0, "{car_file} {lod:?}: mean colour {cb:?} vs {ca:?} in full");
                }
            }
            renderer.remove_meshes(&car.mesh_ids()).unwrap();
        }
    }
}
