//! Steering: kingpin geometry (how tire forces become a moment about the
//! steering axis) and the steering column (inertia, friction, damping).
//!
//! # Kingpin geometry
//!
//! Each front upright turns about a steering axis through the ball joints.
//! At design ride height, in the body frame (ISO: x forward, y left, z up)
//! with the origin at the contact patch:
//!
//! - **Caster** `nu` tilts the axis rearward at the top.
//! - **KPI** (kingpin inclination) `lambda` tilts it inboard at the top.
//! - **Mechanical trail** `t`: the axis meets the ground `t` ahead of the
//!   contact patch.
//! - **Scrub radius** `s`: the axis meets the ground `s` inboard of the
//!   contact patch (positive scrub).
//!
//! Trail and scrub are given at the ground rather than derived from caster
//! and KPI, because the spindle and caster offsets decouple them.
//!
//! Steering turns the wheel (a disc of loaded radius `R`) by `delta` about
//! that axis. The ground holds the wheel at its lowest point C. The moment
//! about the axis is then exact statics:
//!
//! ```text
//!   M = e . ((C - P) x F) + (e . n) Mz        F = Fx hx + Fy hy + Fz n
//! ```
//!
//! with `e` the axis direction, `P` its ground point, `n` the ground normal
//! and `hx`, `hy` the wheel's heading in the ground plane, all in the body
//! frame: with the body pitched or rolled the ground is not level in it
//! (APE-227). That one formula holds every
//! steering-geometry effect the textbooks list separately (Gillespie, ch. 8):
//! Fy x trail; Fx x scrub (torque steer, split-mu braking); and the
//! vertical-load moments from the wheel lifting the car as it turns (KPI
//! and caster "jacking", the low-speed self-centring). By virtual work the
//! vertical part equals `Fz dz_C/d(delta)`, which the tests check.
//!
//! Turning about a tilted axis also cambers the wheel: with positive caster
//! both front wheels lean into the turn. [`KingpinAxis::steer`] returns the
//! wheel's heading and camber for a rotation about the axis; the car uses
//! that camber.
//!
//! The axis is fixed in the upright, so it follows the suspension: at each
//! travel [`KingpinGeometry::moved`] carries it with the upright (camber
//! change about x, the side-view pitch about y, the contact patch's
//! displacement) and measures caster, KPI, trail and scrub again at the
//! ground under the wheel. Front bump with anti-dive geometry pitches the
//! top of the upright rearward (more caster and trail); camber gain tilts
//! the axis inboard (more KPI). The car file gives the geometry at ride
//! height.
//!
//! # The contact patch moves, the car rises (APE-72)
//!
//! The wheel's lowest point C swings with the wheel about the axis: the hub
//! sits a spindle's length from the axis (at hub height, scrub + R tan KPI
//! inboard and R tan caster - trail ahead), so at the FF1600's 25 deg lock
//! the patch moves 22-31 mm fore-aft and up to 17 mm sideways. Because the
//! axis leans, C also moves up or down relative to the body: KPI drops
//! both wheels whichever way you steer (0.9 mm each at lock), and caster
//! swings the hub, a spindle's length outboard of the axis, down on the
//! inside wheel and up on the outside (at lock the inner drops 3.2 mm, the
//! outer rises 1.7 mm: the car leans out, loading the inside front and
//! outside rear, the diagonal that lifts a high-caster car's inside rear
//! wheel). The car uses C, exactly as [`KingpinAxis::steer`] gives it at
//! any angle (the lowest point towards the ground under it,
//! [`SteeredWheel::on_ground`]), as the corner's contact point: the tire is squeezed by the
//! drop, so the body really rises, and the tire force acts where the patch
//! is.
//!
//! That lift and the vertical moment above are the same thing seen from
//! the two ends: by virtual work the Fz part of [`KingpinAxis::moment`] is
//! `Fz dC_z/d(delta)`, the work per radian of lifting the car through the
//! same C. Turning the wheel against it puts that work into the car's
//! height (and the springs' and tires' squeeze); letting go gives it back.
//! Nothing is added on top: the moment is still the one formula, now with
//! the loads the lift itself sets (the diagonal from caster loads the
//! wheel that lifts, so at rest caster centres the wheel too).
//!
//! The upright moving about the axis also moves the patch's material: at
//! `delta'` it slides over the road at `delta' e x (C - P)`
//! ([`KingpinAxis::patch_velocity`]), which the tire takes as slip velocity
//! (at rest: the patch is dragged across the road as well as twisted,
//! [`crate::wheel`]'s bore torque). The suspension's generalised force uses
//! the same motion (see `crate::car`).
//!
//! # Steering gear: ratio and Ackermann, or the rack (APE-223)
//!
//! Without a rack each front wheel's heading comes from the steering-wheel
//! angle through `[steering] ratio` and a fraction `ackermann` of ideal
//! Ackermann (`crate::car`). A car whose front corners are a 3D double
//! wishbone with a tie rod (`[front.hardpoints]`, or a `[front.linkage]`
//! with a `tie_rod`) can steer through its rack instead
//! (`rack_travel_per_rev`, see [`Rack`]): the pinion moves the rack
//! sideways, the rack carries the tie rods' inner joints, and each tie rod
//! turns its upright about the ball joints as far as its length allows
//! (`crate::suspension`). Ackermann, the gear's variation with lock and
//! the bump steer at lock then all follow from the hardpoints; `ratio`
//! (on centre) and `ackermann` (at lock) are derived and the car file's
//! values are checked against them at load ([`ackermann_fraction`]).
//!
//! # Progressive rack (APE-274)
//!
//! A rack can have a variable tooth pitch (`[steering.progressive]`,
//! [`ProgressiveRack`]): the rack moves further per degree of steering
//! wheel towards the lock than on centre, so the gear quickens with lock
//! and the wheel takes fewer turns from stop to stop. It is a curve of the
//! gear against steering-wheel angle, the on-centre value `[steering]
//! ratio`. The rack's travel at a steering-wheel angle is the integral of
//! its pitch, taken as the steering-wheel angle a constant on-centre gear
//! would need for it ([`ProgressiveRack::travel`]); `max_wheel_angle_deg`
//! x `ratio` is that angle at the end stops, so the road-wheel lock and the
//! linkage's Ackermann at the lock are unchanged, and the steering-wheel
//! angle at the stops ([`crate::params::SteeringParams::lock`]) shrinks.
//! Through a rack the pitch multiplies the rack's travel per radian; by
//! `ratio` and `ackermann` it multiplies the mean road-wheel angle's.
//! Either way it enters each wheel's gear d(kingpin angle)/d(steering-wheel
//! angle), so the column still carries the kingpin moments' virtual work,
//! now through the gear at the present angle.
//!
//! # Steering stiffness (APE-252)
//!
//! Through a rack the steering need not be rigid (`[steering.stiffness]`,
//! [`SteeringStiffness`]). Each front wheel's kingpin moment pushes along
//! the rack with its virtual work per metre of rack, `M d(kingpin
//! angle)/d(rack)`. The column (twisting between the rim and the pinion)
//! and the rack's mounts carry both wheels' pushes together; each tie rod
//! only its own. They yield, and the tie rod then pulls its upright from a
//! rack that has moved: in a corner both aligning moments push the same
//! way, the column and the mounts give and both wheels steer less than the
//! rim (understeer, a slower gear under load, a softer on-centre feel);
//! braking about the scrub radius the two moments cancel at the rack and
//! only the tie rods stretch, toeing both wheels out. The rack and the
//! uprights are massless here, so the column still carries exactly the
//! moments' virtual work; the yield follows its target with the same 5 ms
//! lag as the bushes' compliance (`crate::car`), which keeps it quiet at
//! rest against the tire's sticky bristles. This is the part of the
//! compliance steer that depends on the kingpin moment, so on trail and
//! scrub; the bushes' and arms' part, from the tire's forces directly, is
//! `[front.compliance]` (APE-237).
//!
//! # Half-shafts and torque steer (APE-218)
//!
//! A driven front wheel takes its torque through a half-shaft with a
//! constant-velocity joint at each end: the inner one plunging, at the
//! differential (fixed in the body), the outer one in the upright,
//! `outer_inboard` from the wheel centre on its spin axis. Without the
//! joints' positions the shaft's torque is taken along the spin axis
//! ([`KingpinAxis::drive_lever`]). With them (`[front.cv_joints]`,
//! [`KingpinAxis::shaft_lever`]) the shaft runs at an angle to the hub and
//! to the differential's output, and the angles follow the suspension
//! (the upright moves, the differential does not) and the steer (the
//! upright turns about the kingpin).
//!
//! A homokinetic joint is symmetric about the plane bisecting its two
//! shafts, so the torque it passes is a vector normal to that plane: along
//! `a + h` for a shaft along `a` and a hub along `h` at angle `beta`.
//! Turning both at the same speed it delivers the drive torque `T` along
//! each, so the vector is `T (a + h) / (1 + cos beta)`: the hub gets `T`
//! about its spin axis and a secondary couple `T tan(beta / 2)` across it,
//! in the plane of the shafts (Seherr-Thoss, Schmelz and Aucktor,
//! *Universal Joints and Driveshafts*, 2006). The shaft between the joints
//! carries different couples across it at its two ends; a pair of forces
//! at the joint centres, `(C_inner - C_outer) x u / L` with `u` the
//! shaft's direction and `L` its length, balances them (the inner joint
//! plunges, so neither carries an axial force). The hub's moment about the
//! steering axis is the couple's component along it plus that force's
//! moment from the outer joint's centre.
//!
//! On a straight shaft (`a = h = y`) this is exactly `T e . h`, the
//! [`KingpinAxis::drive_lever`] moment. With mirror-image shafts the two
//! sides' moments cancel at the rack; with unequal ones (a transverse
//! engine's differential sits to one side, so one shaft is short and
//! steep) they do not, and the column pulls on power: torque steer. The
//! moment is the virtual work of the mechanism: with the differential
//! held, steering the hub by `d delta` turns the wheel about its spin axis
//! by `d phi` through the joints, and the moment is `-T d phi / d delta`
//! (a test turns each joint's output as the mirror image of its input
//! across the bisecting plane and checks it).
//!
//! The force pair and the couples' components across the spin axis pass
//! from the upright to the body through the links; the suspension's
//! generalised force does not count them (small beside the tire forces).
//!
//! # Column
//!
//! The column torque is the kingpin moments of both front wheels, each
//! through its own steering-gear ratio (with Ackermann the inner and outer
//! wheels turn at different rates), plus the column's own friction and
//! damping. See [`ColumnParams`].
//!
//! # Power steering (APE-265)
//!
//! A road car's electric power steering (`[steering.assist]`,
//! [`AssistParams`]) shares that torque with the driver: its motor adds an
//! assist from a boost curve of the driver's torque and the road speed, so
//! the rim carries the rack's torque less the assist. The rack's torque is
//! still the kingpin moments' virtual work (`CarOutput::rack_torque`);
//! `CarOutput::steering_torque`, what the force feedback plays, is the
//! driver's share.

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use crate::suspension::CornerPose;
use apex_core::math::{Quat, Vec3};
use serde::Deserialize;

/// Kingpin geometry of one front axle, as in the car file.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KingpinGeometry {
    /// Caster angle [rad], positive = top of the axis rearward.
    pub caster: f64,
    /// Kingpin inclination [rad], positive = top of the axis inboard.
    pub kpi: f64,
    /// Ground-level distance the axis meets the ground ahead of the contact
    /// patch [m].
    pub trail: f64,
    /// Ground-level distance the axis meets the ground inboard of the
    /// contact patch [m].
    pub scrub: f64,
}

impl KingpinGeometry {
    /// The geometry after the upright has moved to `pose`, for the wheel on
    /// side `left` with static ISO inclination `camber` (relative to the
    /// body) and loaded radius `radius`. Build the axis from it with the
    /// camber `camber + pose.camber`.
    ///
    /// The upright turns about x by the camber change and about y by the
    /// pitch, about the design contact patch, which moves by
    /// `pose.contact`. The axis turns with it; trail and scrub are measured
    /// again where it meets the ground, from the wheel's lowest point.
    pub fn moved(&self, left: bool, camber: f64, radius: f64, pose: &CornerPose) -> Self {
        let side = if left { 1.0 } else { -1.0 };
        // Turning about +x by a leans the top towards -y: ISO camber falls.
        let q = Quat::from_axis_angle(Vec3::Y, pose.pitch) * Quat::from_axis_angle(Vec3::X, -pose.camber);
        let e = q.rotate(Vec3::new(-self.caster.tan(), -side * self.kpi.tan(), 1.0));
        let p = pose.contact + q.rotate(Vec3::new(self.trail, -side * self.scrub, 0.0));
        let (sg, cg) = camber.sin_cos();
        let centre = pose.contact + q.rotate(Vec3::new(0.0, sg, cg) * radius);
        let g = camber + pose.camber;
        let lowest = centre - Vec3::new(0.0, g.sin(), g.cos()) * radius;
        let ground = p + e * ((lowest.z - p.z) / e.z);
        Self {
            caster: (-e.x).atan2(e.z),
            kpi: (-side * e.y).atan2(e.z),
            trail: ground.x - lowest.x,
            scrub: -side * (ground.y - lowest.y),
        }
    }
}

/// One wheel's steering axis at one suspension position (see
/// [`KingpinGeometry::moved`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KingpinAxis {
    /// Axis direction (unit, upward), body frame.
    e: Vec3,
    /// Axis ground point relative to the design contact patch.
    p: Vec3,
    /// Wheel centre and spin axis at zero steer, relative to the contact patch.
    centre: Vec3,
    spin: Vec3,
    radius: f64,
}

/// The wheel turned about its steering axis.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SteeredWheel {
    /// Rotation about the steering axis [rad].
    pub delta: f64,
    /// Wheel heading in the body x-y plane [rad], ISO (positive = left).
    pub heading: f64,
    /// ISO inclination relative to the body [rad].
    pub camber: f64,
    /// Contact point (lowest point of the wheel) relative to the design
    /// contact patch [m].
    pub contact: Vec3,
    /// Spin axis (unit).
    pub spin: Vec3,
    /// Wheel centre relative to the design contact patch [m].
    pub centre: Vec3,
    /// Loaded radius [m].
    pub radius: f64,
}

impl SteeredWheel {
    /// The same wheel standing on ground with normal `normal` (body frame,
    /// unit): its contact point is the disc's lowest point towards that
    /// ground, not along the body's z (APE-227). There a ground force along
    /// the normal passes through the spin axis, so it does no work on the
    /// wheel's spin and its moment about the steering axis is exactly the
    /// work of lifting the car through the contact point.
    pub fn on_ground(mut self, normal: Vec3) -> Self {
        let down = -(normal - self.spin * self.spin.dot(normal)).try_normalize().unwrap_or(Vec3::Z);
        self.contact = self.centre + down * self.radius;
        self
    }

    /// How fast the heading changes [rad per rad] when the whole wheel turns
    /// at angular velocity `omega` (body frame, per unit of whatever drives
    /// it): the spin axis moves at `omega x spin`.
    pub fn heading_rate(&self, omega: Vec3) -> f64 {
        heading_change(self.spin, omega.cross(self.spin))
    }
}

/// Change of the heading `atan2(-a.x, a.y)` of spin axis `a` moving at `da`.
fn heading_change(a: Vec3, da: Vec3) -> f64 {
    (a.x * da.y - da.x * a.y) / (a.x * a.x + a.y * a.y)
}

/// Rodrigues: rotate `v` about unit axis `e` by `angle`.
fn rotate(v: Vec3, e: Vec3, angle: f64) -> Vec3 {
    let (s, c) = angle.sin_cos();
    v * c + e.cross(v) * s + e * (e.dot(v) * (1.0 - c))
}

impl KingpinAxis {
    /// Axis for the wheel on side `left`, with static ISO inclination
    /// `camber` relative to the body and loaded radius `radius`.
    pub fn new(g: &KingpinGeometry, left: bool, camber: f64, radius: f64) -> Self {
        let side = if left { 1.0 } else { -1.0 };
        let e = Vec3::new(-g.caster.tan(), -side * g.kpi.tan(), 1.0).try_normalize().unwrap_or(Vec3::Z);
        let (sg, cg) = camber.sin_cos();
        Self {
            e,
            p: Vec3::new(g.trail, -side * g.scrub, 0.0),
            centre: Vec3::new(0.0, sg, cg) * radius,
            spin: Vec3::new(0.0, cg, -sg),
            radius,
        }
    }

    /// An axis through `point` along unit `direction`, turning a wheel of
    /// loaded radius `radius` whose centre is `centre` and spin axis `spin`
    /// (unit) at zero turn; all in the body frame, from one origin. A rear
    /// upright turning about its ball joints with its toe (APE-240).
    pub fn through(point: Vec3, direction: Vec3, centre: Vec3, spin: Vec3, radius: f64) -> Self {
        Self { e: direction, p: point, centre, spin, radius }
    }

    /// Axis direction (unit), body frame.
    pub fn axis(&self) -> Vec3 {
        self.e
    }

    /// The wheel turned by `delta` about the axis.
    pub fn steer(&self, delta: f64) -> SteeredWheel {
        let spin = rotate(self.spin, self.e, delta);
        let centre = self.p + rotate(self.centre - self.p, self.e, delta);
        // Lowest point of the disc: straight down within the wheel plane.
        let down = -(Vec3::Z - spin * spin.z).try_normalize().unwrap_or(Vec3::Z);
        SteeredWheel {
            delta,
            heading: (-spin.x).atan2(spin.y),
            camber: (-spin.z).clamp(-1.0, 1.0).asin(),
            contact: centre + down * self.radius,
            spin,
            centre,
            radius: self.radius,
        }
    }

    /// d(heading)/d(delta) at `delta`.
    fn heading_rate(&self, delta: f64) -> f64 {
        let a = rotate(self.spin, self.e, delta);
        heading_change(a, self.e.cross(a))
    }

    /// Velocity of the upright's material point at the contact point C, per
    /// unit rate of turn about the axis [m/rad]: `e x (C - P)`. The patch
    /// slides over the road this fast as the wheel steers (unlike C itself,
    /// which rolls around the tire: they share the vertical part, where C is
    /// lowest, and differ only along the wheel's heading). Body frame.
    pub fn patch_velocity(&self, w: &SteeredWheel) -> Vec3 {
        self.e.cross(w.contact - self.p)
    }

    /// Rotation about the axis that gives the wheel `heading`, and
    /// d(delta)/d(heading) there.
    pub fn solve(&self, heading: f64) -> (f64, f64) {
        let mut delta = heading / self.e.z;
        for _ in 0..4 {
            delta += (heading - self.steer(delta).heading) / self.heading_rate(delta);
        }
        (delta, 1.0 / self.heading_rate(delta))
    }

    /// Moment about the steering axis per N m of drive torque on the hub
    /// [-]: the axis's component along the spin axis. A half-shaft's torque
    /// is reacted in the differential, not in the upright, so on a driven
    /// wheel it adds this to [`Self::moment`]: together the drive force
    /// acts about the wheel-centre offset rather than the scrub radius.
    pub fn drive_lever(&self, w: &SteeredWheel) -> f64 {
        self.e.dot(w.spin)
    }

    /// The half-shaft's moment about the steering axis per N m of drive
    /// torque through constant-velocity joints (APE-218, see the module
    /// docs): what [`Self::drive_lever`] is for a shaft on the spin axis.
    /// `left`: the wheel's side; `shaft.inner` relative to the same design
    /// contact patch as the axis, body frame.
    pub fn shaft_lever(&self, w: &SteeredWheel, left: bool, shaft: &HalfShaft) -> ShaftLever {
        let outward = if left { w.spin } else { -w.spin };
        let outer = w.centre - outward * shaft.outer_inboard;
        let run = outer - shaft.inner;
        let length = run.length();
        let u = run / length; // inner joint to outer
        // The shaft's torque sense: along +y on both sides, as the spin.
        let a = if left { u } else { -u };
        let (h, d) = (w.spin, Vec3::Y);
        // Each joint passes its torque along the bisector of its shafts.
        let hub = (a + h) / (1.0 + a.dot(h));
        let diff = (a + d) / (1.0 + a.dot(d));
        // The shaft's ends carry different couples across it; a pair of
        // forces at its joints balances them. The hub takes this one at
        // the outer joint.
        let force = (diff - hub).cross(u) / length;
        ShaftLever {
            lever: self.e.dot(hub + (outer - self.p).cross(force)),
            inner_angle: a.dot(d).clamp(-1.0, 1.0).acos(),
            outer_angle: a.dot(h).clamp(-1.0, 1.0).acos(),
            length,
        }
    }

    /// Moment about the steering axis [N m] (positive = turning the wheel
    /// left) from the tire's ground forces: `fx`, `fy` along the wheel's
    /// heading and across it, `fz` up, and aligning moment `mz` about the
    /// ground normal. Ground taken level in the body frame (see
    /// [`Self::moment_of`] for the car on its real ground).
    pub fn moment(&self, w: &SteeredWheel, fx: f64, fy: f64, fz: f64, mz: f64) -> f64 {
        let (s, c) = w.heading.sin_cos();
        let force = Vec3::new(c, s, 0.0) * fx + Vec3::new(-s, c, 0.0) * fy + Vec3::Z * fz;
        self.moment_of(w, force, Vec3::Z, mz)
    }

    /// Moment about the steering axis [N m] from the tire's whole ground
    /// force `force` (body frame, acting at the contact point) and its
    /// aligning moment `mz` about the ground normal `normal` (body frame,
    /// unit): `e . ((C - P) x F) + (e . n) Mz`. With the body pitched or
    /// rolled on its springs (steering at rest lifts and rolls it, APE-72)
    /// the ground is not level in the body frame, and the vertical load
    /// tilts with it (APE-227).
    pub fn moment_of(&self, w: &SteeredWheel, force: Vec3, normal: Vec3, mz: f64) -> f64 {
        self.e.dot((w.contact - self.p).cross(force)) + self.e.dot(normal) * mz
    }
}

/// A driven front wheel's half-shaft between its constant-velocity joints
/// (APE-218).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HalfShaft {
    /// Inner joint's centre (fixed in the body) relative to the design
    /// contact patch, body frame [m].
    pub inner: Vec3,
    /// Outer joint's centre inboard of the wheel centre, on the spin axis [m].
    pub outer_inboard: f64,
}

/// [`KingpinAxis::shaft_lever`]'s result.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ShaftLever {
    /// Moment about the steering axis per N m of drive torque [-].
    pub lever: f64,
    /// Each joint's angle between its shafts [rad], at the differential
    /// and at the hub.
    pub inner_angle: f64,
    pub outer_angle: f64,
    /// Joint to joint [m].
    pub length: f64,
}

/// The steering column and rack as the driver's hands feel them, at the
/// steering wheel. The kingpin moments arrive through the rack; these add
/// the mechanism's own losses and mass.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ColumnParams {
    /// Rim, column and rack plus the front wheels and uprights about their
    /// kingpins, reflected through the steering ratio [kg m^2].
    pub inertia: f64,
    /// Coulomb friction of rack, pinion, column bearings and joints [N m].
    pub friction: f64,
    /// Viscous damping [N m s/rad].
    pub damping: f64,
    /// Wheel speed over which friction builds up to its full value [rad/s]
    /// (tanh). A true Coulomb step cannot be rendered: velocity from the
    /// wheel's encoder is noisy around zero and would make it buzz.
    pub friction_speed: f64,
}

impl ColumnParams {
    /// Friction and damping torque at the steering wheel [N m] for wheel
    /// speed `omega` [rad/s]. Always opposes the motion.
    pub fn torque(&self, omega: f64) -> f64 {
        -(self.friction * (omega / self.friction_speed).tanh() + self.damping * omega)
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

/// How much the steering yields between the rim and the road wheels
/// (APE-252), `[steering.stiffness]`. Each part absent is rigid.
///
/// The steering wheel's angle is the rim's; the column twists, the rack
/// shifts in its mounts and each tie rod (with its rod ends) stretches
/// under the force the kingpin moments put into them. The column and the
/// rack mounts carry the sum of both wheels' forces, so a cornering load
/// (both wheels pushing the rack the same way) moves both; each tie rod
/// carries only its own wheel's, so braking about the scrub (the two
/// moments cancel at the rack) still toes the wheels out a little. The
/// rack is massless: what reaches the column is still the virtual work of
/// the kingpin moments; only the road wheels' angle changes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SteeringStiffness {
    /// Torsional stiffness of the column from the rim to the pinion
    /// (shafts, universal joints, splines) [N m/rad].
    #[serde(default)]
    pub column: Option<f64>,
    /// Stiffness of the rack in its housing and the housing on its mounts,
    /// along the rack [N/m].
    #[serde(default)]
    pub rack: Option<f64>,
    /// Each tie rod with its joints, along the rack [N/m].
    #[serde(default)]
    pub tie_rod: Option<f64>,
}

impl SteeringStiffness {
    /// The compliances along the rack [m/N]: of the part both wheels share
    /// (the rack mounts and the column, through `per_rad` m of rack per
    /// radian of steering wheel), and of each tie rod.
    pub fn compliance(&self, per_rad: f64) -> (f64, f64) {
        let shared = self.rack.map_or(0.0, |k| 1.0 / k) + self.column.map_or(0.0, |k| per_rad * per_rad / k);
        (shared, self.tie_rod.map_or(0.0, |k| 1.0 / k))
    }

    /// The column's part of the shared compliance [m/N] (0 if rigid): with
    /// power steering it carries only the driver's torque.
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

/// Electric power steering (APE-265), `[steering.assist]`: a motor that
/// pushes the rack (or turns the column below its torsion bar) the way the
/// driver is already turning it.
///
/// The controller reads the torsion bar between the rim and the pinion,
/// which carries the driver's torque `Td`, and asks the motor for an
/// assist `A(|Td|, v)` from its boost curve (a table here, interpolated
/// in both: zero up to a small deadband, then rising ever steeper, and
/// falling with road speed). The rack's torque at the rim, the virtual
/// work of both kingpin moments, is shared between them:
///
/// ```text
///   T_rack = Td + A(Td, v)        the driver feels Td = T_rack - A
/// ```
///
/// `Td + A(Td)` rises monotonically (the curve never falls), so each rack
/// torque has exactly one split; [`AssistParams::split`] finds it on the
/// table's segments. The motor's torque is capped at `max_torque` (its
/// current limit through its gear, at the rim); past it the driver takes
/// the rest.
///
/// The assist follows through the controller's lag at `bandwidth_hz`. It
/// answers the torsion bar, whose torque falls as the assist rises, so
/// the loop closes at `bandwidth (1 + K)`, `K` the boost curve's slope
/// (Zaremba et al., SAE 980255; Badawy et al., SAE 1999-01-0399): on
/// centre, inside the deadband, a quick rise in the rack's torque reaches
/// the rim almost whole (road feel); where the assist is strong (parking,
/// the snatch of torque steer as the clutch takes up) the motor catches it
/// within a few ms. [`AssistParams::step`] is that loop's exact
/// solution over a step, so it is the same at any step.
///
/// The assist is held between 0 and the rack's torque, so the rim never
/// carries more than the rack alone would, nor against it: when the
/// rack's torque drops or reverses faster than the lag, the assist follows
/// it down at once (a real motor would overshoot for a few ms; on a direct
/// drive wheel that would be a kick the car never made).
///
/// `inertia`, `friction` and `damping` are the motor and its gear as the
/// driver feels them at the rim, after the controller's compensation;
/// they add to `[steering.column]` ([`SteeringParams::felt_column`]).
///
/// [`SteeringParams::felt_column`]: crate::params::SteeringParams::felt_column
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AssistParams {
    /// Road speeds the boost curves are given at [km/h], rising.
    pub speeds_kmh: Vec<f64>,
    /// Driver's torque at the rim [N m], from 0, rising.
    pub driver_torque: Vec<f64>,
    /// Assist at the rim [N m]: one row per speed, one value per driver
    /// torque, from 0 and never falling. Past the last driver torque the
    /// last segment's slope carries on (to `max_torque`).
    pub assist: Vec<Vec<f64>>,
    /// The motor's most torque, at the rim [N m].
    pub max_torque: f64,
    /// The assist's bandwidth [Hz] (first-order lag).
    pub bandwidth_hz: f64,
    /// Motor and gear at the rim, added to the column's [kg m^2, N m,
    /// N m s/rad].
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

    /// The boost curve at road speed `speed` [m/s]: the assist row
    /// interpolated between the two speeds about it (the end rows past
    /// them), as its value at each driver torque's index. Read in place,
    /// with no row built (APE-392: the step allocates nothing).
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

    /// Assist [N m] for a driver's torque `driver` [N m] at `speed` [m/s]:
    /// the boost curve, odd in the torque, capped at the motor's limit.
    pub fn boost(&self, driver: f64, speed: f64) -> f64 {
        let (g, c) = (&self.driver_torque, self.curve(speed));
        let td = driver.abs();
        let n = g.len() - 1;
        let j = g.partition_point(|&x| x <= td).clamp(1, n);
        let a = c(j - 1) + (td - g[j - 1]) * (c(j) - c(j - 1)) / (g[j] - g[j - 1]);
        driver.signum() * a.min(self.max_torque)
    }

    /// The assist [N m] that, at `speed` [m/s], shares the rack's torque at
    /// the rim `rack` [N m] with the driver: `rack = Td + boost(Td)`,
    /// solved exactly on the table's segments. Same sign as `rack`.
    pub fn split(&self, rack: f64, speed: f64) -> f64 {
        self.solve(rack, speed).0
    }

    /// [`Self::split`] and the boost curve's slope there, d(assist)/d(Td)
    /// (0 at the motor's limit).
    fn solve(&self, rack: f64, speed: f64) -> (f64, f64) {
        let (g, c) = (&self.driver_torque, self.curve(speed));
        let r = rack.abs();
        let h = |j: usize| g[j] + c(j);
        let n = g.len() - 1;
        // The segment whose rack torque spans r (the last one past its end).
        let j = (1..=n).find(|&j| h(j) > r).unwrap_or(n);
        let td = g[j - 1] + (r - h(j - 1)) * (g[j] - g[j - 1]) / (h(j) - h(j - 1));
        let assist = r - td;
        if assist >= self.max_torque {
            return (rack.signum() * self.max_torque, 0.0);
        }
        (rack.signum() * assist.max(0.0), (c(j) - c(j - 1)) / (g[j] - g[j - 1]))
    }

    /// Steps the assist `state` [N m] by `dt` towards the split of `rack`
    /// at `speed`, held between 0 and `rack`; returns it. `None` (a new
    /// car): starts at the split.
    ///
    /// The controller asks for `boost(Td)` through its lag at
    /// `bandwidth_hz`, and `Td = rack - assist` falls as the assist rises,
    /// so the loop settles at `bandwidth (1 + K)` with `K` the boost
    /// curve's slope: slowly on centre, fast where the assist is strong.
    /// The step is that linearised loop's exact solution with the rack's
    /// torque held, so it is stable at any step.
    pub fn step(&self, state: &mut Option<f64>, rack: f64, speed: f64, dt: f64) -> f64 {
        let (target, gain) = self.solve(rack, speed);
        let a = match *state {
            None => target,
            Some(a) => target + (a - target) * (-dt * std::f64::consts::TAU * self.bandwidth_hz * (1.0 + gain)).exp(),
        };
        let a = if rack >= 0.0 { a.clamp(0.0, rack) } else { a.clamp(rack, 0.0) };
        *state = Some(a);
        a
    }
}

/// The rack and pinion (APE-223): the steering wheel turns the pinion,
/// which moves the rack, and with it both tie rods' inner joints, sideways.
#[derive(Debug, Clone, PartialEq)]
pub struct Rack {
    /// Rack travel to the car's left (+y) per radian of steering wheel on
    /// centre (positive = left) [m/rad]. Its sign is whichever turns the
    /// wheels left for a left turn: positive with the rack ahead of the
    /// axle (it pushes the steering arms' front ends left), negative behind.
    pub per_rad: f64,
    /// Steering-wheel angle at the rack's end stops [rad].
    pub lock: f64,
    /// The tooth pitch's variation along the rack (APE-274); None: constant.
    pub progressive: Option<ProgressiveRack>,
}

impl Rack {
    /// The rack's position [m, +y] at steering-wheel angle `angle` [rad],
    /// held at its end stops past the lock.
    pub fn position(&self, angle: f64) -> f64 {
        let a = angle.clamp(-self.lock, self.lock);
        self.progressive.as_ref().map_or(a, |p| p.travel(a)) * self.per_rad
    }

    /// The rack's travel per radian of steering wheel at `angle` [m/rad]:
    /// `per_rad` on centre, its at-lock value past the lock.
    pub fn rate(&self, angle: f64) -> f64 {
        self.progressive.as_ref().map_or(1.0, |p| p.gain(angle.clamp(-self.lock, self.lock))) * self.per_rad
    }
}

/// A progressive rack's gear (APE-274): the rack's tooth pitch varies along
/// it. Given as the gear (steering-wheel angle per road-wheel angle, as
/// `[steering] ratio`) at steering-wheel angles from the centre; the pitch
/// (1 / gear) varies linearly between them and holds past the last. The
/// same each way.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProgressiveRack {
    /// Steering-wheel angles [deg], from 0, rising.
    pub steering_wheel_deg: Vec<f64>,
    /// The gear at each [-]; the first is the on-centre `[steering] ratio`.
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

    /// The tooth pitch at steering-wheel angle `angle` [rad], relative to
    /// the centre's [-]: d(travel)/d(angle).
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

    /// The segments: start angle [rad], its pitch, the pitch's slope
    /// [1/rad] and the travel at its start [rad].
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

    /// The rack's travel at steering-wheel angle `angle` [rad], as the
    /// angle the on-centre gear would need for it [rad]: the pitch's
    /// integral. Odd in the angle.
    pub fn travel(&self, angle: f64) -> f64 {
        let a = angle.abs();
        let (a0, g0, slope, at) = self.segments().take_while(|s| s.0 <= a).last().unwrap_or((0.0, 1.0, 0.0, 0.0));
        let u = a - a0;
        (at + g0 * u + 0.5 * slope * u * u).copysign(angle)
    }

    /// The steering-wheel angle [rad] that moves the rack `travel` (as in
    /// [`Self::travel`]): its inverse.
    pub fn angle(&self, travel: f64) -> f64 {
        let t = travel.abs();
        let (a0, g0, slope, at) = self.segments().take_while(|s| s.3 <= t).last().unwrap_or((0.0, 1.0, 0.0, 0.0));
        // 0.5 slope u^2 + g0 u = t - at, the root from 0 up.
        let c = t - at;
        let u = 2.0 * c / (g0 + (g0 * g0 + 2.0 * slope * c).max(0.0).sqrt());
        (a0 + u).copysign(travel)
    }
}

/// The fraction of ideal Ackermann [-] a pair of road-wheel angles gives,
/// in the terms `[steering] ackermann` uses: the wheels aim at turn
/// centres that differ by `ackermann` x the track, so `cot(outer) -
/// cot(inner) = ackermann x track / wheelbase` (1: both aim at one point on
/// the rear axle's line, 0: parallel, negative: anti-Ackermann). Angles
/// [rad], the same sign, inner the wheel on the inside of the turn.
pub fn ackermann_fraction(inner: f64, outer: f64, wheelbase: f64, track: f64) -> f64 {
    wheelbase * (1.0 / outer.tan() - 1.0 / inner.tan()) / track
}

#[cfg(test)]
pub(crate) mod tests {

    /// A progressive rack's travel is its pitch integrated: its slope is
    /// the pitch (1 on centre, the on-centre gear over the local one), it
    /// is odd, holds the last pitch past the last point, and `angle` is
    /// its inverse (APE-274).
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
        // The travel to 380 deg: 40 + 180 (1 + 14/11) / 2 + 160 x 14/11 deg.
        let k = 14.0 / 11.0;
        assert!((p.travel(380f64.to_radians()).to_degrees() - (40.0 + 90.0 * (1.0 + k) + 160.0 * k)).abs() < 1e-9);
        // Tables it refuses.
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

    /// A drive torque on the hub (tire force Fx = T / r at the ground, the
    /// shaft's T reacted elsewhere) turns the wheel about its kingpin as the
    /// same force at the wheel centre would: about the wheel-centre offset.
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
                let (s, c) = w.heading.sin_cos();
                let at_centre = axis.e.dot((centre - axis.p).cross(Vec3::new(c, s, 0.0) * fx));
                let total = axis.moment(&w, fx, 0.0, 0.0, 0.0) + fx * r * axis.drive_lever(&w);
                assert!((total - at_centre).abs() < 1e-9, "left {left} steer {steer}: {total} vs {at_centre}");
                // Positive wheel-centre offset: drive toes the wheel in.
                assert!(if left { total < 0.0 } else { total > 0.0 }, "left {left}: {total}");
            }
        }
    }
    use super::*;

    const R: f64 = 0.26;

    /// Reflects `v` across the plane through the origin with normal `n`.
    fn reflect(v: Vec3, n: Vec3) -> Vec3 {
        let n = n.try_normalize().unwrap();
        v - n * (2.0 * v.dot(n))
    }

    /// The inner joint `[ahead, towards the centreline, up]` from the patch.
    fn shaft_for(left: bool, inner: [f64; 3]) -> HalfShaft {
        let side = if left { 1.0 } else { -1.0 };
        HalfShaft { inner: Vec3::new(inner[0], -side * inner[1], inner[2]), outer_inboard: 0.04 }
    }

    /// A straight shaft along the spin axis gives back the drive lever.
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

    /// The lever is the virtual work of the joints: with the differential
    /// held, steering the hub turns the wheel about its spin axis through
    /// the two joints (each turns its output as the mirror image of its
    /// input across the plane bisecting its shafts), and the shaft's
    /// moment about the kingpin is `-T d(phi)/d(delta)`.
    #[test]
    fn the_shaft_lever_is_the_virtual_work_of_the_joints() {
        let g = geometry();
        for left in [true, false] {
            let side = if left { 1.0 } else { -1.0 };
            let axis = KingpinAxis::new(&g, left, side * -0.02, R);
            for inner in [[0.0, 0.40, R + 0.05], [0.03, 0.70, R - 0.04], [-0.02, 0.30, R + 0.12]] {
                let shaft = shaft_for(left, inner);
                // The hub's material frame with the differential's held at
                // the identity: both joints' reflections applied to it.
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
                // The spin about h0 that, after the steer, gives the frame:
                // Q = Rot(e, -delta) R(delta) R(0)^T must turn about h0.
                let phi = |delta: f64| {
                    let f = hub_frame(delta);
                    let apply = |v: Vec3| rotate(f[0] * at0[0].dot(v) + f[1] * at0[1].dot(v) + f[2] * at0[2].dot(v), axis.e, -delta);
                    let q = apply(h0);
                    assert!((q - h0).length() < 1e-9, "the hub's spin axis must follow the steer: {q:?} vs {h0:?}");
                    let v = h0.cross(Vec3::X).try_normalize().unwrap();
                    let w = apply(v);
                    h0.dot(v.cross(w)).atan2(v.dot(w))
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

    /// Mirror-image shafts cancel at the rack; unequal ones pull.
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
            // Tilted axis: a little more rotation than heading.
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
            // Left wheel toes out = steers left (+); right wheel steers right.
            assert!((m - if left { 75.0 } else { -75.0 }).abs() < 1e-9, "{m}");
        }
    }

    /// The vertical-load moment is the virtual work of lifting the car:
    /// M = Fz dz_C/d(delta) with C the wheel's lowest point.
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

    /// Equal loads, both wheels turned the same way: KPI lifts the car
    /// whichever way you steer, so the summed moment centres the wheel and
    /// grows with steer. Caster's lift is diagonal and cancels.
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
        // KPI alone, against the small-angle estimate: the spindle (scrub +
        // R tan KPI from the axis at hub height) swings down by its length x
        // sin KPI x (1 - cos delta), lifting the car. Within 5 %.
        let g = KingpinGeometry { caster: 0.0, trail: 0.0, ..geometry() };
        let (l, r) = (KingpinAxis::new(&g, true, 0.0, R), KingpinAxis::new(&g, false, 0.0, R));
        let m = l.moment(&l.steer(0.1), 0.0, 0.0, 1100.0, 0.0) + r.moment(&r.steer(0.1), 0.0, 0.0, 1100.0, 0.0);
        let estimate = -2.0 * 1100.0 * (g.scrub + R * g.kpi.tan()) * g.kpi.sin() * 0.1f64.sin();
        assert!((m / estimate - 1.0).abs() < 0.05, "{m} vs {estimate}");
        // Caster with trail puts the hub ahead of the axis, which drops as it
        // swings and gives some of that back.
        assert!(small < 0.0 && small > m, "{small} vs KPI alone {m}");
        // Caster alone: the hub (R tan caster - trail ahead of the axis) drops
        // as it swings and the wheel cambers, so it assists the steer, but
        // less than KPI centres.
        let g = KingpinGeometry { kpi: 0.0, scrub: 0.0, ..geometry() };
        let (l, r) = (KingpinAxis::new(&g, true, 0.0, R), KingpinAxis::new(&g, false, 0.0, R));
        let c = l.moment(&l.steer(0.1), 0.0, 0.0, 1100.0, 0.0) + r.moment(&r.steer(0.1), 0.0, 0.0, 1100.0, 0.0);
        assert!(c > 0.0 && c < -m, "caster alone {c}, KPI alone {m}");
    }

    /// The contact point swings with the wheel exactly, to full lock and
    /// past it: the upright turns rigidly about the axis (hub on its circle,
    /// spin axis at a fixed angle to the axis), C stays R below the hub in
    /// the wheel's plane where the rim is lowest, and the patch's material
    /// moves at `patch_velocity`: as C does vertically and across the
    /// wheel, differing only along the heading (C rolls round the tire).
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
                let (s, c) = w.heading.sin_cos();
                let across = Vec3::new(-s, c, 0.0);
                assert!((v.z - dc.z).abs() < 1e-8 && (v.dot(across) - dc.dot(across)).abs() < 1e-8, "{v:?} vs {dc:?}");
            }
        }
    }

    /// The contact point's height against the closed forms for an axis
    /// leaning one way only (zero static camber): the hub, `a` along the
    /// axis from its ground point, drops on its circle by (R - a cos tilt)
    /// (1 - cos delta) while the wheel leans, lifting its lowest point by
    /// R (1 - sqrt(1 - (spin z)^2)). Exact at any angle.
    #[test]
    fn contact_height_matches_the_closed_forms() {
        let (kpi, caster, s, t) = (9f64.to_radians(), 7f64.to_radians(), 0.025, 0.02);
        for left in [true, false] {
            let k = KingpinAxis::new(&KingpinGeometry { kpi, scrub: s, ..vertical_through_patch() }, left, 0.0, R);
            let a = R * kpi.cos() - s * kpi.sin();
            let c = KingpinAxis::new(&KingpinGeometry { caster, trail: t, ..vertical_through_patch() }, left, 0.0, R);
            let b = R * caster.cos() + t * caster.sin();
            for delta in [-0.8, -0.44, -0.2, 0.1, 0.44, 0.8] {
                let lean = kpi.sin() * kpi.cos() * (1.0 - f64::cos(delta));
                let z = a * kpi.cos() + (R - a * kpi.cos()) * delta.cos() - R * (1.0 - lean * lean).sqrt();
                assert!((k.steer(delta).contact.z - z).abs() < 1e-12, "KPI, delta {delta}");
                // KPI: both wheels drop (lift the car) whichever way.
                assert!(z < 0.0);
                let lean = caster.sin() * delta.sin();
                let z = b * caster.cos() + (R - b * caster.cos()) * delta.cos() - R * (1.0 - lean * lean).sqrt();
                assert!((c.steer(delta).contact.z - z).abs() < 1e-12, "caster, delta {delta}");
            }
        }
        // At 25 deg: KPI alone lifts the car 0.9 mm per wheel; the full
        // placeholder geometry drops the inner (left) wheel 3.2 mm and
        // raises the outer 1.7 mm, swinging the patch 22-31 mm fore-aft.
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
            // Turning left: both tops lean left (+ISO), about sin(caster) sin(delta).
            let gamma = k.steer(delta).camber;
            let estimate = g.caster.sin() * 0.3f64.sin();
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

    /// The axis turns with the upright: pitching the top rearward adds that
    /// much caster, leaning the top inboard (negative camber change on the
    /// left) adds that much KPI. A pure translation changes nothing.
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
            // The hub swings back over the patch while the axis' ground point
            // swings forward: the lowest point moves back, trail grows.
            assert!(pitched.trail > g.trail + 0.002, "{pitched:?}");
            let leaned = g.moved(left, camber, R, &pose(Vec3::ZERO, -side * 0.01, 0.0));
            assert!((leaned.kpi - g.kpi - 0.01).abs() < 2e-4, "{leaned:?}");
            assert!((leaned.caster - g.caster).abs() < 2e-4);
        }
    }

    /// A boost table like a road car's (APE-265), for the tests.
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

    /// The split puts the rack's torque where the boost curve says, odd in
    /// the torque, on the table, past its end and at the motor's limit.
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
            // Inside the deadband the driver holds it all.
            assert_eq!(a.split(0.4, speed), 0.0);
        }
        // The motor's limit: the driver takes the rest.
        assert_eq!(a.split(200.0, 0.0), 60.0);
        // Halfway between the speeds, halfway between the curves.
        assert!((a.boost(2.0, 50.0 / 3.6) - 7.5).abs() < 1e-12);
        // Past the last driver torque the last segment's slope carries on.
        assert!((a.boost(5.0, 0.0) - 60.0f64.min(69.0)).abs() < 1e-12);
        assert!((a.boost(4.5, 100.0 / 3.6) - 18.0).abs() < 1e-12);
    }

    /// The assist follows a rack torque that rises, holds, drops and
    /// reverses: never more than the rack nor against it, settled on the
    /// split, and the same at 1 kHz and 360 Hz.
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
        // The loop closes at (1 + slope) x its bandwidth: where the curve
        // is steep (slope 19) it catches up within 2 ms, on its shallow
        // start (slope 4) it is still on its way.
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
        // Full friction plus damping well above the friction speed.
        assert!((c.torque(3.0) + 0.3 + 0.6).abs() < 1e-3);
        assert!(c.torque(0.03).abs() < 0.1 * 0.3 + 0.01);
    }
}
