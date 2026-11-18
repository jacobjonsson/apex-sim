//! Double-wishbone suspension kinematics, bump stops and droop limits.
//!
//! A double wishbone moves the wheel, at any instant, as a rotation about
//! an instant centre (IC) in the front view and another in the side view.
//! Those two points set the motion at ride height:
//!
//! - **Front view.** The IC lies `fv_swing_arm_length` inboard of the contact
//!   patch, at the height that puts the roll centre (where the line from the
//!   contact patch through the IC crosses the car's centreline) at
//!   `roll_centre_height`. In bump the wheel tilts about the IC: camber gain
//!   is 1 / swing-arm length [rad per m], top of the wheel inboard. The
//!   contact patch also moves sideways (scrub), outward by rc / (t / 2) per
//!   metre of bump.
//! - **Side view.** The IC lies `sv_swing_arm_length` towards the middle of
//!   the car at `sv_ic_height`. In bump the upright pitches about it and the
//!   contact patch moves fore-aft. That gives anti-dive (front) and anti-lift
//!   (rear) from brake forces reacted on the upright (outboard brakes), and
//!   anti-squat (rear) and anti-lift on power (front) from drive torque
//!   arriving through a driven axle's half-shafts (a chassis-mounted
//!   differential).
//! - **Bump steer:** a constant toe change per metre of travel.
//!
//! # Non-linear: the linkage
//!
//! Fixed instant centres are only right at ride height. With a [`Linkage`]
//! (the default car has one) the front view is a real four-bar: lower and
//! upper wishbones, as seen from the front, pivoting on the chassis, and the
//! upright between their ball joints. The ball joints sit on the upright's
//! axis (the steering axis at the front: KPI and scrub radius), at the given
//! heights; each wishbone points from its ball joint at the design IC and
//! has the given length. So at ride height the IC, and with it the roll
//! centre, camber gain and scrub, are exactly those of the linear model; away
//! from it the wishbones swing through arcs, the IC moves and the curves
//! bend: short upper arms gain camber faster in bump, the roll centre drops
//! as the car settles and moves sideways as it rolls (each side's force line
//! goes through its own, moving IC). The side view rotates exactly about the
//! fixed side-view IC, so anti-dive/-lift/-squat change a little with
//! travel, and the upright's pitch changes the caster.
//!
//! # In 3D: hardpoints and the tie rod (APE-73)
//!
//! A linkage with a tie rod (a toe link at the rear) is solved in 3D, as a
//! real double wishbone: each wishbone swings about the axis through its two
//! chassis pivots, the upright hangs between the ball joints, and the tie
//! rod, from a fixed inner joint (the rack held still, or the chassis) to the
//! steering arm, sets how far the upright turns about its ball-joint axis.
//! Assembly is closed-form for a given lower-arm angle (the upper ball joint
//! on its circle at the upright's length from the lower, then the tie rod on
//! its sphere), and a Newton step on that angle finds the travel; the rates
//! come from the linkage's velocities (a rigid-body twist), not from
//! differences. One description gives both views: the front-view IC, roll
//! centre and camber curve; the side-view IC, and with it the
//! anti-dive/-lift/-squat ([`CornerPose::anti_brake`]) and the upright's
//! pitch (caster), from where the pivot axes, inclined in side view, carry
//! the ball joints. An axis not swept in plan view moves its ball joint
//! along a straight line in side view, so with both unswept the IC rides up
//! and down with the wheel and the anti percentages barely change (the
//! fixed IC let them fall ~10 % of their value per 10 mm of bump); swept
//! axes bend them. And the bump-steer curve: the toe change the tie rod
//! forces.
//!
//! The upright's motion is split as the car uses it: an unsteered part
//! (pitch about y after a camber turn about x, carrying the ball-joint axis
//! where the wishbones put it), which moves the contact patch and the
//! steering axis, plus a turn about the ball-joint axis (the steering axis
//! at the front), which is the bump steer. The car turns the wheel about
//! that axis by the bump steer as it does for the driver's steer, so, as
//! there, the contact patch swings with that turn too (APE-72, see
//! [`crate::steering`]).
//!
//! The hardpoints are given (`[front.hardpoints]` in the car file, a
//! manufacturer's or setup sheet's points), or built from the front-view
//! linkage and the linear model: the ball joints on the steering axis (now
//! with its caster and trail), each wishbone's pivot axis as fore-aft as it
//! can be while moving its ball joint the way the linear model's instant
//! centres do at ride height, with the front-view arm length; the tie rod's
//! inner joint at the height that gives the linear bump steer. Built that
//! way, the ride-height rates are the linear model's (to 1e-9) and the
//! hardpoints only add the shape away from it, as the front-view linkage
//! does. Built axes can be swept in plan view (`sweep_deg`, APE-237): each
//! turned about its ball joint's velocity, so ride height is unchanged,
//! but the arm then reaches forward or back to its joint, whose path curves
//! fore-aft in side view, and the anti percentages change with travel
//! (front pivots inboard: anti-dive falls in bump). Given ones must agree
//! with the linear values in the car file (the loader checks, and says
//! what they give).
//!
//! # Compliance
//!
//! [`Compliance`]: the bushes, links and rack give a little under the
//! tire's forces, so the wheel toes and leans by a small angle per kN of
//! lateral and braking force (APE-237); the car adds it to the steer and
//! camber.
//!
//! Without a linkage the linear model is used (fixed instant centres,
//! constant rates), kept for comparison.
//!
//! The car uses the pose as generalised-force coefficients (virtual work): a
//! force F at the contact patch pushes on the suspension with F . J, where
//! J is the contact-patch motion per metre of bump at the current travel; a
//! half-shaft torque T pushes with T x (upright pitch per metre). Whatever
//! the springs do not carry goes straight through the links into the body:
//! geometric load transfer, jacking and the anti effects.
//!
//! # Bump stops and droop limits
//!
//! [`BumpStop`]: a progressive rubber that starts carrying load `gap` into
//! bump, its rate rising with the square of its compression. With
//! `hysteresis` it pushes harder squashing than recovering, like real
//! rubber: a hysteresis force that follows the travel at twice the rubber's
//! rate and saturates at +-`hysteresis` x the elastic force (a spring and a
//! slider in series, rate-independent). Reversing walks it smoothly from the
//! loading curve to the unloading one over about `hysteresis` x (force /
//! rate) of travel, so a small vibration is elastic, there is no step in
//! force to chatter on, and the loop is the same at any step rate. A full
//! squash and release loses about 2 `hysteresis` of the elastic energy.
//! With `damping` it also loses more the faster it is squashed (APE-237):
//! a viscous force rising with its rate, faded in over its first 2 mm; the
//! rubber still only pushes.
//! [`DroopLimit`]: the damper at full extension (or a droop strap) holds the
//! wheel to the body below `droop` of rebound travel: a stiff, damped stop
//! that can only pull the wheel up, never push it away. Both act along the
//! travel, like the spring.
//!
//! Sign conventions: travel is positive in bump (wheel moving up relative to
//! the body); it is the vertical motion of the contact patch, so J.z = 1.
//! Body frame ISO: x forward, y left, z up.

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use apex_core::math::Vec3;
use serde::Deserialize;

/// Kinematics of one corner: [`CornerKinematics::pose`] at any travel. The
/// rates at ride height are kept as fields.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CornerKinematics {
    /// Contact-patch motion relative to the body per metre of bump at ride
    /// height, body frame (z = 1).
    pub contact_rate: Vec3,
    /// ISO inclination change relative to the body per metre of bump at ride
    /// height [rad/m].
    pub camber_rate: f64,
    /// Steer change per metre of bump [rad/m], ISO sign (positive = left).
    pub steer_rate: f64,
    /// Upright rotation about body +y per metre of bump at ride height [rad/m].
    pub pitch_rate: f64,
    /// +1 left, -1 right.
    side: f64,
    /// Side-view IC relative to the design contact patch: (x, height).
    sv_ic: (f64, f64),
    /// Front-view linkage, solved in the left wheel's frame; None = linear
    /// (or 3D).
    linkage: Option<Linkage>,
    /// The 3D linkage, solved in the left wheel's frame; when present it
    /// replaces the front-view linkage and the side-view IC.
    spatial: Option<SpatialLinkage>,
}

/// The corner at one travel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CornerPose {
    /// Travel [m], positive in bump.
    pub travel: f64,
    /// Contact-patch displacement from its design position, body frame [m]
    /// (z = travel).
    pub contact: Vec3,
    /// d(contact)/d(travel), body frame (z = 1): the generalised-force
    /// direction.
    pub contact_rate: Vec3,
    /// Change of ISO inclination relative to the body [rad].
    pub camber: f64,
    /// d(camber)/d(travel) [rad/m].
    pub camber_rate: f64,
    /// Steer [rad], ISO sign, and its rate with travel at a fixed rack
    /// [rad/m]: the bump steer, plus the rack's steer when it is moved
    /// ([`CornerKinematics::pose_with_rack`]).
    pub steer: f64,
    pub steer_rate: f64,
    /// d(steer)/d(rack) at a fixed travel [rad/m], the rack moving to the
    /// car's left (+y); 0 without a tie rod to steer through.
    pub steer_per_rack: f64,
    /// Upright rotation about body +y [rad] and its rate [rad/m].
    pub pitch: f64,
    pub pitch_rate: f64,
    /// The axis the upright turns about when its toe changes (through the
    /// ball joints of a 3D linkage); None for the linear kinematics and the
    /// front-view linkage, which have no such axis.
    pub toe_axis: Option<ToeAxis>,
}

/// The upright's turning axis at one travel: the line through the lower and
/// upper ball joints, about which the tie rod (or toe link) turns it. Body
/// frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ToeAxis {
    /// The lower ball joint, relative to the upright's material point at the
    /// design contact patch (`CornerPose::contact`) [m].
    pub point: Vec3,
    /// Unit direction, lower to upper ball joint.
    pub direction: Vec3,
}

impl CornerPose {
    /// Anti-dive (front) or anti-lift (rear) at this travel: the share of
    /// the braking load transfer onto (front) or off (rear) the axle that
    /// its links carry, for outboard brakes taking `brake_share` of the
    /// braking. The contact patch's fore-aft motion per metre of bump is the
    /// side-view force line's slope (towards the side-view IC); at ride
    /// height it is [`AxleGeometry::anti_brake`].
    pub fn anti_brake(&self, front: bool, brake_share: f64, cg_height: f64, wheelbase: f64) -> f64 {
        let ahead = if front { 1.0 } else { -1.0 };
        ahead * self.contact_rate.x * wheelbase / cg_height * brake_share
    }

    /// Anti-squat (rear) or anti-lift on power (front) at this travel for
    /// an axle driven through half-shafts carrying all the drive (see
    /// [`AxleGeometry::anti_squat`]): the drive force at the ground moves
    /// with the contact patch, the shaft torque with the upright's pitch.
    pub fn anti_squat(&self, front: bool, wheel_radius: f64, cg_height: f64, wheelbase: f64) -> f64 {
        let toward_middle = if front { -1.0 } else { 1.0 };
        -toward_middle * (self.contact_rate.x + wheel_radius * self.pitch_rate) * wheelbase / cg_height
    }

    /// The unsteered upright's angular velocity per metre of bump, body
    /// frame [rad/m]: the camber turn about x, then the pitch about y (as
    /// [`crate::steering::KingpinGeometry::moved`] turns it). With
    /// `contact_rate` it is the upright's whole twist: a point X fixed in
    /// the unsteered upright moves `contact_rate + turn_rate x (X -
    /// contact)` per metre.
    pub fn turn_rate(&self) -> Vec3 {
        let (s, c) = self.pitch.sin_cos();
        Vec3::new(-self.camber_rate * c, self.pitch_rate, self.camber_rate * s)
    }

    /// The side-view instant centre at this travel, (ahead, above) the
    /// design contact patch [m] (body frame, the ground at the patch is at
    /// `travel`): where the upright's unsteered side-view motion turns
    /// about. None when it does not pitch.
    pub fn sv_instant_centre(&self) -> Option<(f64, f64)> {
        (self.pitch_rate.abs() > 1e-12)
            .then(|| (self.contact.x + 1.0 / self.pitch_rate, self.contact.z - self.contact_rate.x / self.pitch_rate))
    }
}

/// One axle's geometry, as in the car file.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AxleGeometry {
    /// Track width [m].
    pub track: f64,
    /// Roll centre height above the ground at design ride height [m].
    pub roll_centre_height: f64,
    /// Front-view swing-arm length, contact patch to IC [m].
    pub fv_swing_arm_length: f64,
    /// Side-view swing-arm length, wheel to IC, towards the car's middle [m].
    pub sv_swing_arm_length: f64,
    /// Side-view IC height above the ground [m].
    pub sv_ic_height: f64,
    /// Toe-in per metre of bump [rad/m].
    pub bump_steer: f64,
    /// Front-view hardpoints; None = linear kinematics. With a tie rod the
    /// linkage is solved in 3D.
    pub linkage: Option<LinkageGeometry>,
    /// Given 3D hardpoints (replace `linkage`); None = none given.
    pub hardpoints: Option<Hardpoints>,
}

/// What the front-view four-bar is built from (besides the design IC).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinkageGeometry {
    /// Lower and upper ball joint heights above the ground at ride height [m].
    pub ball_joint_heights: [f64; 2],
    /// Lower and upper wishbone lengths in the front view, ball joint to
    /// chassis pivot [m].
    pub arm_lengths: [f64; 2],
    /// Inclination of the upright's ball-joint axis, top inboard [rad], and
    /// where it meets the ground inboard of the contact patch [m]. At the
    /// front: the steering axis (KPI, scrub radius).
    pub axis_inclination: f64,
    pub axis_offset: f64,
    /// The axis' side-view tilt, top rearward [rad], and where it meets
    /// the ground ahead of the contact patch [m]. At the front: caster and
    /// mechanical trail. The front-view linkage ignores them; the 3D one
    /// puts the ball joints there.
    pub axis_caster: f64,
    pub axis_trail: f64,
    /// Static ISO inclination of the left wheel [rad] (negative = top inboard).
    pub static_camber: f64,
    /// Loaded radius at static load [m].
    pub wheel_radius: f64,
    /// The tie rod (toe link at the rear); present = solved in 3D.
    pub tie_rod: Option<TieRodGeometry>,
    /// Plan-view sweep of the lower and upper wishbones' pivot axes when
    /// the 3D linkage is built [rad]: positive turns the axis' front end
    /// inboard (towards the car's centreline). 0 = as fore-aft as the
    /// linear model allows (see [`AxleGeometry::hardpoints`]).
    pub pivot_sweep: [f64; 2],
}

/// A tie rod for a linkage built from the linear model, left wheel's frame
/// (x forward, y outward, z up, from the design contact patch) [m].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TieRodGeometry {
    /// The outer joint, on the upright's steering arm.
    pub outer: Vec3,
    /// The inner joint's x and y (rack end or chassis bracket); its height
    /// is set so the bump steer at ride height is the linear model's.
    pub inner: (f64, f64),
}

/// One wishbone's hardpoints.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Wishbone {
    /// Chassis pivots: two points on the axis the wishbone swings about
    /// (only that axis matters to the kinematics).
    pub front: Vec3,
    pub rear: Vec3,
    /// The outer ball joint, on the upright.
    pub ball_joint: Vec3,
}

/// A corner's suspension hardpoints at design ride height, left wheel's
/// frame: x forward, y outward, z up, from the design contact patch [m].
/// The ball joints' line is the upright's axis (the steering axis at the
/// front).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hardpoints {
    pub lower: Wishbone,
    pub upper: Wishbone,
    /// Tie rod (toe link): inner joint (rack end or chassis), outer joint
    /// (steering arm, on the upright).
    pub tie_rod: [Vec3; 2],
    /// Static ISO inclination of the left wheel [rad] and loaded radius [m].
    pub static_camber: f64,
    pub wheel_radius: f64,
}

/// What an axle's kinematics are at ride height, in the linear model's
/// terms (see [`AxleGeometry`]): what given hardpoints must agree with.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RideHeightValues {
    /// [m]
    pub roll_centre_height: f64,
    pub fv_swing_arm_length: f64,
    pub sv_swing_arm_length: f64,
    pub sv_ic_height: f64,
    /// Toe-in per metre of bump [rad/m].
    pub bump_steer: f64,
}

impl Hardpoints {
    /// The ball-joint axis as steering geometry (see
    /// [`crate::steering::KingpinGeometry`]): caster and KPI [rad], where it
    /// meets the ground ahead of and inboard of the contact patch [m].
    pub fn axis(&self) -> (f64, f64, f64, f64) {
        let (l, u) = (self.lower.ball_joint, self.upper.ball_joint);
        let e = u - l;
        let ground = l - e * (l.z / e.z);
        ((-e.x).atan2(e.z), (-e.y).atan2(e.z), ground.x, -ground.y)
    }

    /// The same points moved by `shift` (e.g. from the contact patch to
    /// the axle line on the car's centreline: the car file's frame).
    pub fn shifted(&self, shift: Vec3) -> Self {
        let m = |p: Vec3| p + shift;
        let w = |a: &Wishbone| Wishbone { front: m(a.front), rear: m(a.rear), ball_joint: m(a.ball_joint) };
        Self { lower: w(&self.lower), upper: w(&self.upper), tie_rod: self.tie_rod.map(m), ..*self }
    }
}

impl AxleGeometry {
    /// Kinematics of the corner on side `left` of the `front` or rear axle.
    ///
    /// # Panics
    /// If the linkage cannot be assembled (see [`AxleGeometry::validate`]).
    pub fn corner(&self, front: bool, left: bool) -> CornerKinematics {
        let side = if left { 1.0 } else { -1.0 };
        // Side-view IC towards the middle: behind the front wheels, ahead of
        // the rears. Rotating the upright about it to raise the contact patch
        // moves the patch away from the IC by height / length per metre.
        let toward_middle = if front { -1.0 } else { 1.0 };
        let sv = self.sv_ic_height / self.sv_swing_arm_length;
        let spatial = self
            .hardpoints(front)
            .and_then(|h| h.map(|h| SpatialLinkage::new(&h)).transpose())
            .expect("linkage validated when the car was loaded");
        CornerKinematics {
            contact_rate: Vec3::new(-toward_middle * sv, side * self.roll_centre_height / (0.5 * self.track), 1.0),
            camber_rate: -side / self.fv_swing_arm_length,
            steer_rate: -side * self.bump_steer,
            pitch_rate: toward_middle / self.sv_swing_arm_length,
            side,
            sv_ic: (toward_middle * self.sv_swing_arm_length, self.sv_ic_height),
            linkage: if spatial.is_some() {
                None
            } else {
                self.linkage.map(|g| Linkage::new(&g, self.fv_ic()).expect("linkage validated when the car was loaded"))
            },
            spatial,
        }
    }

    /// Checks that the linkage (if any) assembles and moves through +-80
    /// mm, and that given hardpoints agree with the linear values.
    pub fn validate(&self, front: bool) -> Result<(), String> {
        let range = if let Some(h) = self.hardpoints(front)? {
            let l = SpatialLinkage::new(&h)?;
            if self.hardpoints.is_some() {
                self.check_ride_height(&l.ride_height_values(front, self.track))?;
            }
            l.range
        } else if let Some(g) = &self.linkage {
            Linkage::new(g, self.fv_ic())?.range
        } else {
            return Ok(());
        };
        if range.0 > -0.08 || range.1 < 0.08 {
            return Err(format!(
                "linkage only moves from {:.0} to {:+.0} mm of travel (needs +-80 mm)",
                range.0 * 1e3,
                range.1 * 1e3
            ));
        }
        Ok(())
    }

    /// Given hardpoints must give the car file's linear values at ride
    /// height (they are the linear model, the comparison runs and the rig's
    /// reference), within what rounding the file's numbers needs.
    fn check_ride_height(&self, v: &RideHeightValues) -> Result<(), String> {
        let close = |a: f64, b: f64, abs: f64, rel: f64| (a - b).abs() <= abs + rel * b.abs();
        let ok = close(v.roll_centre_height, self.roll_centre_height, 1e-3, 0.0)
            && close(v.fv_swing_arm_length, self.fv_swing_arm_length, 0.0, 0.01)
            && close(v.sv_swing_arm_length, self.sv_swing_arm_length, 0.0, 0.01)
            && close(v.sv_ic_height, self.sv_ic_height, 1e-3, 0.0)
            && close(v.bump_steer.to_degrees(), self.bump_steer.to_degrees(), 0.05, 0.0);
        if ok {
            return Ok(());
        }
        Err(format!(
            "hardpoints give roll_centre_height = {:.4}, fv_swing_arm_length = {:.3}, sv_swing_arm_length = {:.3}, \
             sv_ic_height = {:.4}, bump_steer_deg_per_m = {:.3}; the axle's values must match (within 1 mm, 1 %, 0.05 deg/m)",
            v.roll_centre_height,
            v.fv_swing_arm_length,
            v.sv_swing_arm_length,
            v.sv_ic_height,
            v.bump_steer.to_degrees()
        ))
    }

    /// The 3D hardpoints of the left corner: as given, or built from the
    /// linkage and the linear model when the linkage has a tie rod (see the
    /// module docs); None without either.
    pub fn hardpoints(&self, front: bool) -> Result<Option<Hardpoints>, String> {
        if self.hardpoints.is_some() {
            return Ok(self.hardpoints);
        }
        let Some(g) = &self.linkage else { return Ok(None) };
        let Some(tie_rod) = &g.tie_rod else { return Ok(None) };
        let [hl, hu] = g.ball_joint_heights;
        if !(hl > 0.0 && hu > hl && g.arm_lengths.iter().all(|&a| a > 0.05) && g.wheel_radius > 0.0) {
            return Err("linkage: need 0 < lower < upper ball joint height and arm lengths > 50 mm".into());
        }
        if g.pivot_sweep.iter().any(|s| s.is_nan() || s.abs() > 30f64.to_radians()) {
            return Err("linkage: sweep_deg must be within +-30 deg".into());
        }
        // The linear model's motion of the left corner at ride height, per
        // metre of bump: the contact patch's velocity and the unsteered
        // upright's turn (camber about x, pitch about y).
        let k = self.corner_linear(front);
        let omega = Vec3::new(-k.camber_rate, k.pitch_rate, 0.0);
        // Ball joints on the axis (steering axis: KPI, scrub, caster, trail).
        let e = Vec3::new(-g.axis_caster.tan(), -g.axis_inclination.tan(), 1.0);
        let ground = Vec3::new(g.axis_trail, -g.axis_offset, 0.0);
        let (lbj, ubj) = (ground + e * hl, ground + e * hu);
        let velocity = |p: Vec3| k.contact_rate + omega.cross(p);
        // Each wishbone: its pivot axis lies in the plane through its ball
        // joint across that joint's velocity, as fore-aft as it can, then
        // turned in that plane by the sweep (front end inboard for a
        // positive sweep: about the velocity, so the joint still moves as
        // the linear model has it at ride height); the arm reaches it
        // across both, inboard, the front-view length long. Swept, the arm
        // reaches forward or back to its joint, so the joint's path curves
        // fore-aft in side view and the anti percentages change with
        // travel (APE-237).
        let arm = |bj: Vec3, len: f64, sweep: f64| -> Result<Wishbone, String> {
            let n = velocity(bj).try_normalize().ok_or("linkage: a ball joint does not move")?;
            let axis = (Vec3::X - n * n.x).try_normalize().ok_or("linkage: a ball joint moves fore-aft")?;
            // axis x n is horizontal-ish and inboard (-y) for an upward n.
            let axis = if sweep == 0.0 { axis } else { axis * sweep.cos() + axis.cross(n) * sweep.sin() };
            let out = axis.cross(n);
            let out = if out.y < 0.0 { -out } else { out };
            let pivot = bj - out * len;
            Ok(Wishbone { front: pivot + axis * PIVOT_SPREAD, rear: pivot - axis * PIVOT_SPREAD, ball_joint: bj })
        };
        // The tie rod turns the upright about its ball-joint axis u as fast
        // as the linear bump steer needs: the heading of the spin axis
        // (0, cos g, -sin g) changes at omega.y tan g + omega.z per unit
        // turn rate omega.
        let u = (ubj - lbj).try_normalize().ok_or("linkage: ball joints coincide")?;
        let tan_g = g.static_camber.tan();
        let turn = (k.steer_rate - omega.y * tan_g) / (u.y * tan_g + u.z);
        let omega = omega + u * turn;
        let outer = tie_rod.outer;
        let v = velocity(lbj) + omega.cross(outer - lbj);
        // Inner joint where the rod lies across the outer joint's velocity.
        let (x, y) = tie_rod.inner;
        if v.z.abs() < 1e-3 {
            return Err("linkage.tie_rod: the outer joint does not rise with the wheel".into());
        }
        let inner = Vec3::new(x, y, outer.z - ((x - outer.x) * v.x + (y - outer.y) * v.y) / v.z);
        if (inner - outer).length() < 0.05 {
            return Err("linkage.tie_rod: the rod must be longer than 50 mm".into());
        }
        Ok(Some(Hardpoints {
            lower: arm(lbj, g.arm_lengths[0], g.pivot_sweep[0])?,
            upper: arm(ubj, g.arm_lengths[1], g.pivot_sweep[1])?,
            tie_rod: [inner, outer],
            static_camber: g.static_camber,
            wheel_radius: g.wheel_radius,
        }))
    }

    /// The linear model of the left corner.
    fn corner_linear(&self, front: bool) -> CornerKinematics {
        Self { linkage: None, hardpoints: None, ..*self }.corner(front, true)
    }

    /// Front-view IC at ride height in the left wheel's frame: (y outward
    /// from the contact patch, height).
    fn fv_ic(&self) -> V2 {
        V2::new(-self.fv_swing_arm_length, self.fv_ic_height())
    }

    /// Front-view IC height above the ground [m].
    pub fn fv_ic_height(&self) -> f64 {
        self.roll_centre_height * self.fv_swing_arm_length / (0.5 * self.track)
    }

    /// Camber gain [rad per m of bump], negative = top of the wheel inboard.
    pub fn camber_gain(&self) -> f64 {
        -1.0 / self.fv_swing_arm_length
    }

    /// Fraction of the braking load transfer onto (front) or off (rear) this
    /// axle that its links carry instead of its springs, for outboard brakes
    /// taking `brake_share` of the braking. Front: anti-dive, rear: anti-lift.
    pub fn anti_brake(&self, brake_share: f64, cg_height: f64, wheelbase: f64) -> f64 {
        self.sv_ic_height / self.sv_swing_arm_length * wheelbase / cg_height * brake_share
    }

    /// Anti-squat fraction for an axle driven through half-shafts from a
    /// chassis-mounted differential (the drive force acts at the wheel
    /// centre, `wheel_radius` above the ground), carrying all the drive:
    /// the share of the drive's load transfer its links carry. At the rear
    /// it holds the rear up (anti-squat); at the front, with the side-view
    /// IC behind the wheel, it pulls the front down (anti-lift on power).
    /// With all-wheel drive scale it by the axle's share of the drive.
    pub fn anti_squat(&self, wheel_radius: f64, cg_height: f64, wheelbase: f64) -> f64 {
        (self.sv_ic_height - wheel_radius) / self.sv_swing_arm_length * wheelbase / cg_height
    }
}

impl CornerKinematics {
    /// True when the front view is a solved linkage, false for the linear
    /// model.
    pub fn is_linkage(&self) -> bool {
        self.linkage.is_some() || self.spatial.is_some()
    }

    /// True when the linkage is solved in 3D (hardpoints and a tie rod).
    pub fn is_spatial(&self) -> bool {
        self.spatial.is_some()
    }

    /// Checks the rack can move `span` [m] each way through the whole
    /// travel ([`SpatialLinkage::check_rack`]); Err without a 3D linkage.
    pub fn check_rack(&self, span: f64) -> Result<(), String> {
        self.spatial.as_ref().ok_or("steering through the rack needs a tie rod: [front.hardpoints] or a [front.linkage] with a tie_rod")?.check_rack(span)
    }

    /// The corner at `travel` [m], the rack centred.
    pub fn pose(&self, travel: f64) -> CornerPose {
        self.pose_with_rack(travel, 0.0)
    }

    /// The corner at `travel` [m] with the rack moved `rack` [m] to the
    /// car's left (+y) from centre: the tie rod's inner joint moves with
    /// it, so the steer is the rack's and the bump steer together. Only a
    /// 3D linkage has a rack to move; otherwise this is [`Self::pose`].
    pub fn pose_with_rack(&self, travel: f64, rack: f64) -> CornerPose {
        if let Some(sp) = &self.spatial {
            let s = self.side;
            // The linkage is solved in the left wheel's frame (y outward):
            // the rack moving left moves the left inner joint outward and
            // the right one inward.
            let st = sp.solve(travel, s * rack);
            return CornerPose {
                travel,
                contact: Vec3::new(st.contact.x, s * st.contact.y, travel),
                contact_rate: Vec3::new(st.contact_rate.x, s * st.contact_rate.y, 1.0),
                camber: s * st.camber,
                camber_rate: s * st.camber_rate,
                steer: s * st.steer,
                steer_rate: s * st.steer_rate,
                steer_per_rack: st.steer_per_rack,
                pitch: st.pitch,
                pitch_rate: st.pitch_rate,
                toe_axis: (st.ubj - st.lbj).try_normalize().map(|u| {
                    let mirror = |v: Vec3| Vec3::new(v.x, s * v.y, v.z);
                    ToeAxis { point: mirror(st.lbj - st.contact), direction: mirror(u) }
                }),
            };
        }
        let steer = self.steer_rate * travel;
        let Some(linkage) = &self.linkage else {
            return CornerPose {
                travel,
                contact: self.contact_rate * travel,
                contact_rate: self.contact_rate,
                camber: self.camber_rate * travel,
                camber_rate: self.camber_rate,
                steer,
                steer_rate: self.steer_rate,
                steer_per_rack: 0.0,
                pitch: self.pitch_rate * travel,
                pitch_rate: self.pitch_rate,
                toe_axis: None,
            };
        };
        let fv = linkage.solve(travel);
        let (pitch, dz_dpitch) = self.side_view(travel);
        let (x_ic, h) = self.sv_ic;
        let (s, c) = pitch.sin_cos();
        let s_ = self.side;
        CornerPose {
            travel,
            contact: Vec3::new(x_ic * (1.0 - c) - h * s, s_ * fv.contact.y, travel),
            contact_rate: Vec3::new((x_ic * s - h * c) / dz_dpitch, s_ * fv.contact_rate, 1.0),
            camber: s_ * fv.camber,
            camber_rate: s_ * fv.camber_rate,
            steer,
            steer_rate: self.steer_rate,
            steer_per_rack: 0.0,
            pitch,
            pitch_rate: 1.0 / dz_dpitch,
            toe_axis: None,
        }
    }

    /// Side view: the upright pitches by `pitch` about the fixed side-view IC
    /// so that the contact patch rises `travel`. Returns the pitch and
    /// d(height)/d(pitch).
    fn side_view(&self, travel: f64) -> (f64, f64) {
        let (x_ic, h) = self.sv_ic;
        // Contact patch height after rotating about +y by p:
        // z = h + x_ic sin p - h cos p.
        let mut p = travel * self.pitch_rate;
        let mut rate = x_ic;
        for _ in 0..12 {
            let (s, c) = p.sin_cos();
            let err = x_ic * s + h * (1.0 - c) - travel;
            rate = x_ic * c + h * s;
            if err.abs() < 1e-14 {
                break;
            }
            p -= err / rate;
        }
        (p, rate)
    }

    /// The front-view linkage at `travel`, for drawing the wishbones and
    /// upright; None for the linear model. Read-only: the physics never
    /// calls it.
    pub fn linkage_points(&self, travel: f64) -> Option<LinkagePoints> {
        let s = self.side;
        if let Some(sp) = &self.spatial {
            // The front view of the 3D linkage: each pivot axis where it
            // crosses its ball joint's design fore-aft plane.
            let st = sp.solve(travel, 0.0);
            let body = |p: Vec3| (s * p.y, p.z);
            return Some(LinkagePoints {
                lower_pivot: body(sp.lower.through_x(sp.lbj0.x)),
                upper_pivot: body(sp.upper.through_x(sp.ubj0.x)),
                lower_ball_joint: body(st.lbj),
                upper_ball_joint: body(st.ubj),
                wheel_centre: body(st.centre),
            });
        }
        let l = self.linkage.as_ref()?;
        let st = l.solve(travel);
        let body = |p: V2| (s * p.y, p.z);
        Some(LinkagePoints {
            lower_pivot: body(l.lower_pivot),
            upper_pivot: body(l.upper_pivot),
            lower_ball_joint: body(st.lbj),
            upper_ball_joint: body(st.ubj),
            wheel_centre: body(st.centre),
        })
    }

    /// Front-view instant centre at `travel`, body (y, z) relative to the
    /// design contact patch; None for the linear model or parallel arms.
    pub fn fv_instant_centre(&self, travel: f64) -> Option<(f64, f64)> {
        if self.spatial.is_some() {
            // Where the unsteered upright's motion, seen in the contact
            // patch's fore-aft plane, turns about: the upright turns about
            // x at -camber rate (x cos pitch), the patch moves (J.y, 1).
            let p = self.pose(travel);
            let w = -p.camber_rate * p.pitch.cos();
            return (w.abs() > 1e-12).then(|| (p.contact.y - 1.0 / w, p.contact.z + p.contact_rate.y / w));
        }
        let l = self.linkage.as_ref()?;
        let ic = l.solve(travel).ic?;
        Some((self.side * ic.y, ic.z))
    }
}

/// The front-view linkage at one travel (see
/// [`CornerKinematics::linkage_points`]): body (y, z) relative to the design
/// contact patch, so outboard is +y on the left and -y on the right. The
/// chassis pivots are fixed; the ball joints and wheel centre move with the
/// travel. The side view (fore-aft) is not included.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LinkagePoints {
    pub lower_pivot: (f64, f64),
    pub upper_pivot: (f64, f64),
    pub lower_ball_joint: (f64, f64),
    pub upper_ball_joint: (f64, f64),
    pub wheel_centre: (f64, f64),
}

/// Where an axle's two force lines cross in the front view, body (y, z)
/// relative to the ground plane under the design contact patches and the
/// car's centreline: the kinematic roll centre for those two poses. Each
/// line runs through its contact patch perpendicular to the patch's motion.
/// None if the lines are parallel.
pub fn roll_centre(track: f64, left: &CornerPose, right: &CornerPose) -> Option<(f64, f64)> {
    // Point and direction (along the line) for each side.
    let line = |p: &CornerPose, y0: f64| {
        let point = V2::new(y0 + p.contact.y, p.contact.z);
        // Perpendicular to (J.y, 1).
        (point, V2::new(1.0, -p.contact_rate.y))
    };
    let (a, da) = line(left, 0.5 * track);
    let (b, db) = line(right, -0.5 * track);
    let ic = intersect(a, da, b, db)?;
    Some((ic.y, ic.z))
}

/// A progressive bump stop, acting along the travel.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BumpStop {
    /// Bump travel at which the rubber starts carrying load [m].
    pub gap: f64,
    /// Rate at the wheel as it touches [N/m].
    pub rate: f64,
    /// Compression at which the rate has doubled [m]: rate(x) = rate (1 +
    /// (x / progression)^2), up to 10 x rate (the rubber goes solid).
    pub progression: f64,
    /// Share of the elastic force the rubber adds squashing and loses
    /// recovering (see the module docs); absent = 0, elastic.
    #[serde(default)]
    pub hysteresis: f64,
    /// Viscous damping at the wheel as the rubber touches [N s/m], rising
    /// with its rate (see [`Self::damping_force`]); absent = 0, the loss is
    /// rate-independent (hysteresis only).
    #[serde(default)]
    pub damping: f64,
}

/// Rate multiple at which a bump stop stops stiffening.
const BUMP_STOP_MAX_RATE: f64 = 10.0;

/// The hysteresis force's rate between the loading and unloading curves,
/// as a multiple of the rubber's own rate [-].
const HYSTERESIS_RATE: f64 = 2.0;

/// Squash over which the rubber's damping fades in from nothing as it
/// touches [m]: its face meets the stop gradually, so the force has no
/// step at contact.
const RUBBER_DAMPING_ONSET: f64 = 0.002;

impl BumpStop {
    /// Force [N] (>= 0, pushing the wheel down) at `travel`.
    pub fn force(&self, travel: f64) -> f64 {
        let x = travel - self.gap;
        if x <= 0.0 {
            return 0.0;
        }
        let p = self.progression;
        // Where rate(x) reaches its cap, then straight on at that rate.
        let solid = p * (BUMP_STOP_MAX_RATE - 1.0).sqrt();
        let progressive = |x: f64| self.rate * (x + x * x * x / (3.0 * p * p));
        if x <= solid { progressive(x) } else { progressive(solid) + BUMP_STOP_MAX_RATE * self.rate * (x - solid) }
    }

    /// d(force)/d(travel) [N/m].
    pub fn stiffness(&self, travel: f64) -> f64 {
        let x = travel - self.gap;
        if x <= 0.0 {
            return 0.0;
        }
        let r = x / self.progression;
        self.rate * (1.0 + r * r).min(BUMP_STOP_MAX_RATE)
    }

    /// The hysteresis force [N] after the rubber has moved by `dx` to
    /// `travel`, from `h` before: it follows the travel at twice the
    /// rubber's rate and saturates at +-`hysteresis` x [`Self::force`]
    /// (0 off the rubber). The rubber pushes with force + this. Call it
    /// once per step with the step's travel change; without hysteresis it
    /// stays 0.
    pub fn hysteresis_force(&self, h: f64, travel: f64, dx: f64) -> f64 {
        let bound = self.hysteresis * self.force(travel);
        (h + HYSTERESIS_RATE * self.stiffness(travel) * dx).clamp(-bound, bound)
    }

    /// The rubber's viscous force [N] at `travel` squashing at `rate`
    /// [m/s] (negative recovering): `damping` x its rate relative to where
    /// it touches (a Kelvin-Voigt rubber: the damping stiffens with it),
    /// faded in over the first 2 mm. The car adds it to the elastic and
    /// hysteresis forces and keeps the sum >= 0: a rubber recovering
    /// faster than it can follow lets go, it never pulls.
    pub fn damping_force(&self, travel: f64, rate: f64) -> f64 {
        let x = travel - self.gap;
        if x <= 0.0 || self.damping == 0.0 {
            return 0.0;
        }
        self.damping * (self.stiffness(travel) / self.rate) * (x / RUBBER_DAMPING_ONSET).min(1.0) * rate
    }

    pub fn validate(&self) -> Result<(), String> {
        if !(self.gap >= 0.0 && self.rate > 0.0 && self.progression > 0.0) {
            return Err("bump_stop: gap must be >= 0, rate and progression > 0".into());
        }
        if !(self.damping >= 0.0 && self.damping < 1e5) {
            return Err("bump_stop: damping must be in [0, 1e5) N s/m".into());
        }
        if !(0.0..=0.5).contains(&self.hysteresis) {
            return Err("bump_stop: hysteresis must be in [0, 0.5]".into());
        }
        Ok(())
    }
}

/// The droop limit: full extension of the damper, a stiff damped stop.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DroopLimit {
    /// Rebound travel at which the stop is reached [m] (positive number).
    pub droop: f64,
}

/// Droop stop stiffness [N/m] and damping [N s/m] at the wheel: a stiff
/// rebound rubber (2 mm under a 1000 N corner). Its ~30 Hz mode against a
/// 14-16 kg wheel is resolved at 360 Hz too.
const DROOP_STOP_RATE: f64 = 5.0e5;
const DROOP_STOP_DAMPING: f64 = 2500.0;

impl DroopLimit {
    /// Force along the travel [N] at `travel` moving at `rate`: <= 0, it
    /// only ever pulls the wheel up towards the body.
    pub fn force(&self, travel: f64, rate: f64) -> f64 {
        let pen = -self.droop - travel;
        if pen <= 0.0 {
            return 0.0;
        }
        -(DROOP_STOP_RATE * pen - DROOP_STOP_DAMPING * rate).max(0.0)
    }
}

/// Compliance steer and camber (APE-237): the bushes, the rack and its
/// mounts, the links and the upright give a little under the tire's
/// forces, so the wheel toes and leans by a small angle per kN. Linear and
/// quasi-static (the bushes settle much faster than the car moves); the
/// car lets it follow the tire's forces with a 5 ms lag (`car.rs`,
/// `COMPLIANCE_LAG`). A
/// rose-jointed racing car gives hundredths of a degree per kN, a road
/// car on rubber bushes a tenth or more.
#[derive(Debug, Clone, Copy, PartialEq, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Compliance {
    /// Toe-out per kN of lateral force pushing the tire inboard (the
    /// outside wheel in a corner) [deg/kN]; negative = toe-in. At the front
    /// toe-out under cornering is understeer; at the rear oversteer.
    #[serde(default)]
    pub lateral_toe_deg_per_kn: f64,
    /// Toe-out per kN of braking force (rearward at the contact patch)
    /// [deg/kN]; drive force toes in by the same rate.
    #[serde(default)]
    pub braking_toe_deg_per_kn: f64,
    /// Camber change, top of the wheel outward, per kN of lateral force
    /// pushing the tire inboard [deg/kN].
    #[serde(default)]
    pub lateral_camber_deg_per_kn: f64,
}

impl Compliance {
    /// (steer, ISO inclination) [rad] relative to the body of the corner
    /// on side `left`, under tire forces `fx` (forward) and `fy` (to the
    /// wheel's left) [N] in the wheel's frame.
    pub fn deflection(&self, left: bool, fx: f64, fy: f64) -> (f64, f64) {
        let side = if left { 1.0 } else { -1.0 };
        let kn = |deg_per_kn: f64| deg_per_kn.to_radians() * 1e-3;
        let inboard = -side * fy;
        // Toe-out turns the wheel's front outward: +y on the left.
        let toe_out = kn(self.lateral_toe_deg_per_kn) * inboard - kn(self.braking_toe_deg_per_kn) * fx;
        // Top outward: positive inclination on the left (ISO, y left).
        (side * toe_out, side * kn(self.lateral_camber_deg_per_kn) * inboard)
    }

    pub fn is_zero(&self) -> bool {
        *self == Self::default()
    }

    pub fn validate(&self) -> Result<(), String> {
        let ok = [self.lateral_toe_deg_per_kn, self.braking_toe_deg_per_kn, self.lateral_camber_deg_per_kn]
            .iter()
            .all(|v| v.abs() <= 1.0);
        if ok { Ok(()) } else { Err("compliance: each value must be within +-1 deg/kN".into()) }
    }
}

// ------------------------------------------------------------ the linkage

/// A point or direction in a front view: y outward (the left wheel's +y),
/// z up, relative to the design contact patch.
#[derive(Debug, Clone, Copy, PartialEq)]
struct V2 {
    y: f64,
    z: f64,
}

impl V2 {
    const fn new(y: f64, z: f64) -> Self {
        Self { y, z }
    }
    fn add(self, o: Self) -> Self {
        Self::new(self.y + o.y, self.z + o.z)
    }
    fn sub(self, o: Self) -> Self {
        Self::new(self.y - o.y, self.z - o.z)
    }
    fn scale(self, k: f64) -> Self {
        Self::new(self.y * k, self.z * k)
    }
    fn cross(self, o: Self) -> f64 {
        self.y * o.z - self.z * o.y
    }
    fn len(self) -> f64 {
        self.y.hypot(self.z)
    }
    /// Rotated +90 deg (about +x): the velocity of a unit rotation.
    fn perp(self) -> Self {
        Self::new(-self.z, self.y)
    }
    fn rotate(self, angle: f64) -> Self {
        let (s, c) = angle.sin_cos();
        Self::new(self.y * c - self.z * s, self.y * s + self.z * c)
    }
    fn angle(self) -> f64 {
        self.z.atan2(self.y)
    }
}

/// Intersection of the lines a + s da and b + t db.
fn intersect(a: V2, da: V2, b: V2, db: V2) -> Option<V2> {
    let den = da.cross(db);
    if den.abs() < 1e-12 * da.len() * db.len() {
        return None;
    }
    Some(a.add(da.scale(b.sub(a).cross(db) / den)))
}

/// Front-view four-bar of the left wheel: chassis, lower wishbone, upright,
/// upper wishbone. The wheel is rigid on the upright.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Linkage {
    lower_pivot: V2,
    upper_pivot: V2,
    lower_arm: f64,
    upper_arm: f64,
    /// Ball joints and wheel centre at ride height.
    lbj: V2,
    ubj: V2,
    centre: V2,
    /// Ball joint to ball joint [m], and that line's angle at ride height.
    coupler: f64,
    coupler_angle: f64,
    /// Lower arm angle at ride height [rad].
    phi0: f64,
    /// Which of the two assemblies: sign of (upper pivot - LBJ) x (UBJ - LBJ).
    branch: f64,
    camber0: f64,
    radius: f64,
    /// Travel range the linkage assembles over [m]; outside it the pose is
    /// extrapolated along the edge's rates.
    range: (f64, f64),
}

/// The left front-view linkage solved at one lower-arm angle.
#[derive(Debug, Clone, Copy, PartialEq)]
struct FvState {
    phi: f64,
    /// Contact patch (lowest point of the wheel).
    contact: V2,
    /// ISO inclination change from ride height [rad].
    camber: f64,
    /// d(contact.z)/d(phi).
    dz_dphi: f64,
    /// d(contact.y)/d(travel) and d(camber)/d(travel).
    contact_rate: f64,
    camber_rate: f64,
    /// Instant centre of the upright (where the wishbone lines cross).
    ic: Option<V2>,
    /// Ball joints and wheel centre (for drawing; physics does not use them).
    lbj: V2,
    ubj: V2,
    centre: V2,
}

impl Linkage {
    fn new(g: &LinkageGeometry, ic: V2) -> Result<Self, String> {
        let [hl, hu] = g.ball_joint_heights;
        let [al, au] = g.arm_lengths;
        if !(hl > 0.0 && hu > hl && al > 0.0 && au > 0.0 && g.wheel_radius > 0.0) {
            return Err("linkage: need 0 < lower < upper ball joint height and arm lengths > 0".into());
        }
        let (s, t) = (g.axis_offset, g.axis_inclination.tan());
        let lbj = V2::new(-s - hl * t, hl);
        let ubj = V2::new(-s - hu * t, hu);
        let towards_ic = |bj: V2, len: f64| -> Result<V2, String> {
            let d = ic.sub(bj);
            if d.len() < 1e-6 {
                return Err("linkage: a ball joint sits on the instant centre".into());
            }
            Ok(bj.add(d.scale(len / d.len())))
        };
        let lower_pivot = towards_ic(lbj, al)?;
        let upper_pivot = towards_ic(ubj, au)?;
        let r = g.wheel_radius;
        let (sg, cg) = g.static_camber.sin_cos();
        let up = ubj.sub(lbj);
        let mut l = Self {
            lower_pivot,
            upper_pivot,
            lower_arm: al,
            upper_arm: au,
            lbj,
            ubj,
            centre: V2::new(r * sg, r * cg),
            coupler: up.len(),
            coupler_angle: up.angle(),
            phi0: lbj.sub(lower_pivot).angle(),
            branch: upper_pivot.sub(lbj).cross(up).signum(),
            camber0: g.static_camber,
            radius: r,
            range: (0.0, 0.0),
        };
        // How far it moves each way, in 1 mm steps, up to 150 mm.
        let reach = |dir: f64| -> f64 {
            let mut q: f64 = 0.0;
            while q.abs() < 0.15 && l.try_solve(q + dir * 1e-3).is_some() {
                q += dir * 1e-3;
            }
            q
        };
        l.range = (reach(-1.0), reach(1.0));
        if l.range.0 > -0.001 || l.range.1 < 0.001 {
            return Err("linkage: does not move from ride height".into());
        }
        Ok(l)
    }

    /// Assembles the linkage at lower-arm angle `phi`; None if the upper
    /// wishbone cannot reach.
    fn at(&self, phi: f64) -> Option<FvState> {
        let lbj = self.lower_pivot.add(V2::new(phi.cos(), phi.sin()).scale(self.lower_arm));
        // Upper ball joint: on the circle about the upper pivot and on the
        // circle about the lower ball joint.
        let d = self.upper_pivot.sub(lbj);
        let dist = d.len();
        let a = (self.coupler * self.coupler - self.upper_arm * self.upper_arm + dist * dist) / (2.0 * dist);
        let h2 = self.coupler * self.coupler - a * a;
        if h2 < 0.0 || dist < 1e-9 {
            return None;
        }
        let u = d.scale(1.0 / dist);
        let mid = lbj.add(u.scale(a));
        let ubj = [mid.add(u.perp().scale(h2.sqrt())), mid.sub(u.perp().scale(h2.sqrt()))]
            .into_iter()
            .find(|p| d.cross(p.sub(lbj)).signum() == self.branch)?;
        let turn = ubj.sub(lbj).angle() - self.coupler_angle;
        let centre = lbj.add(self.centre.sub(self.lbj).rotate(turn));
        // Turning the upright about +x leans the top towards -y: ISO
        // inclination falls by the turn.
        let camber = self.camber0 - turn;
        let contact = centre.sub(V2::new(camber.sin(), camber.cos()).scale(self.radius));

        // Velocities for a unit lower-arm rate: the upright turns at w with
        // v_ubj = v_lbj + w perp(ubj - lbj) = psi perp(ubj - upper pivot).
        let v_lbj = lbj.sub(self.lower_pivot).perp();
        let (p1, p2) = (ubj.sub(lbj).perp(), ubj.sub(self.upper_pivot).perp());
        let det = -p1.y * p2.z + p2.y * p1.z;
        if det.abs() < 1e-15 {
            return None; // toggle position
        }
        let w = (v_lbj.y * p2.z - p2.y * v_lbj.z) / det;
        // The contact point moves with the upright at this instant (the
        // lowest point of a rolling disc has the material point's velocity).
        let v_c = v_lbj.add(contact.sub(lbj).perp().scale(w));
        if v_c.z.abs() < 1e-12 {
            return None;
        }
        let ic = intersect(self.lower_pivot, lbj.sub(self.lower_pivot), self.upper_pivot, ubj.sub(self.upper_pivot));
        Some(FvState {
            phi,
            contact,
            camber: -turn,
            dz_dphi: v_c.z,
            contact_rate: v_c.y / v_c.z,
            camber_rate: -w / v_c.z,
            ic,
            lbj,
            ubj,
            centre,
        })
    }

    /// Lower-arm angle that raises the contact patch by `travel` (Newton).
    fn try_solve(&self, travel: f64) -> Option<FvState> {
        let start = self.at(self.phi0)?;
        let mut st = self.at(self.phi0 + travel / start.dz_dphi)?;
        for _ in 0..30 {
            let err = st.contact.z - travel;
            if err.abs() < 1e-13 {
                return Some(st);
            }
            st = self.at(st.phi - err / st.dz_dphi)?;
        }
        ((st.contact.z - travel).abs() < 1e-9).then_some(st)
    }

    /// As `try_solve`, extrapolated along the end's rates past the range.
    fn solve(&self, travel: f64) -> FvState {
        // A non-finite travel (a blown-up step) solves at ride height and
        // propagates through `beyond` rather than panicking on the physics
        // thread.
        let q = if travel.is_finite() { travel.clamp(self.range.0, self.range.1) } else { 0.0 };
        let mut st = self.try_solve(q).expect("inside the linkage's range");
        let beyond = travel - q;
        if beyond != 0.0 {
            let shift = V2::new(st.contact_rate, 1.0).scale(beyond);
            st.contact = st.contact.add(shift);
            st.camber += st.camber_rate * beyond;
            // Drawing only: the upright moves with the patch.
            st.lbj = st.lbj.add(shift);
            st.ubj = st.ubj.add(shift);
            st.centre = st.centre.add(shift);
        }
        st
    }
}

// --------------------------------------------------------- the 3D linkage

/// Where built hardpoints put each wishbone's chassis pivots, either side
/// of the ball joint's foot on the axis [m]. Only the axis matters to the
/// kinematics; this is for drawing and printing.
const PIVOT_SPREAD: f64 = 0.15;

/// Rodrigues: `v` turned about unit axis `e` by `angle`.
fn rotate(v: Vec3, e: Vec3, angle: f64) -> Vec3 {
    let (s, c) = angle.sin_cos();
    v * c + e.cross(v) * s + e * (e.dot(v) * (1.0 - c))
}

/// The unsteered upright's turn: about x by -`camber`, then about y by
/// `pitch` (as [`crate::steering::KingpinGeometry::moved`] turns the
/// steering axis).
fn turn_upright(v: Vec3, camber: f64, pitch: f64) -> Vec3 {
    let (sc, cc) = camber.sin_cos();
    let w = Vec3::new(v.x, v.y * cc + v.z * sc, -v.y * sc + v.z * cc);
    let (sp, cp) = pitch.sin_cos();
    Vec3::new(w.x * cp + w.z * sp, w.y, -w.x * sp + w.z * cp)
}

/// Angle t with a cos t + b sin t = c on branch `sign` (+-1), wrapped to
/// (-pi, pi]; None if no angle reaches.
fn solve_angle(a: f64, b: f64, c: f64, sign: f64) -> Option<f64> {
    let k = c / a.hypot(b);
    if k.is_nan() || k.abs() > 1.0 {
        return None;
    }
    let t = b.atan2(a) + sign * k.acos();
    Some(if t > std::f64::consts::PI { t - std::f64::consts::TAU } else { t })
}

/// The branch (+-1) of [`solve_angle`] that gives an angle of 0, the
/// design position.
fn branch_at_zero(a: f64, b: f64, c: f64) -> Result<f64, String> {
    let near = |sign: f64| solve_angle(a, b, c, sign).map_or(f64::INFINITY, f64::abs);
    let sign = if near(1.0) <= near(-1.0) { 1.0 } else { -1.0 };
    if near(sign) > 1e-6 {
        return Err("hardpoints: the linkage does not assemble at ride height (a link is the wrong length)".into());
    }
    if b.abs() < 1e-9 * a.hypot(b) {
        return Err("hardpoints: the linkage is at a dead centre at ride height".into());
    }
    Ok(sign)
}

/// A wishbone swinging about its chassis pivot axis.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Arm {
    /// The ball joint's foot on the axis, and the axis (unit, forward).
    pivot: Vec3,
    axis: Vec3,
    /// Foot to ball joint at design (r0), and r0 turned a quarter about
    /// the axis.
    r0: Vec3,
    b0: Vec3,
}

impl Arm {
    fn new(w: &Wishbone) -> Result<Self, String> {
        let axis = (w.front - w.rear).try_normalize().filter(|_| (w.front - w.rear).length() > 1e-3);
        let axis = axis.ok_or("hardpoints: a wishbone's front and rear pivots coincide")?;
        let axis = if axis.x < 0.0 { -axis } else { axis };
        let pivot = w.rear + axis * (w.ball_joint - w.rear).dot(axis);
        let r0 = w.ball_joint - pivot;
        if r0.length() < 0.05 {
            return Err("hardpoints: a ball joint is within 50 mm of its wishbone's pivot axis".into());
        }
        Ok(Self { pivot, axis, r0, b0: axis.cross(r0) })
    }

    /// The ball joint with the arm turned `angle` from design.
    fn at(&self, angle: f64) -> Vec3 {
        let (s, c) = angle.sin_cos();
        self.pivot + self.r0 * c + self.b0 * s
    }

    /// The point on the axis at fore-aft position `x`.
    fn through_x(&self, x: f64) -> Vec3 {
        self.pivot + self.axis * ((x - self.pivot.x) / self.axis.x)
    }
}

/// The 3D double wishbone and tie rod of the left wheel (see the module
/// docs), in its frame: x forward, y outward, z up, from the design contact
/// patch. The wheel is rigid on the upright.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SpatialLinkage {
    lower: Arm,
    upper: Arm,
    /// Ball joints at design, their distance and the unit axis through them.
    lbj0: Vec3,
    ubj0: Vec3,
    coupler: f64,
    e0: Vec3,
    /// e0 in the y-z plane: length and angle, to solve the camber turn.
    e0_yz: (f64, f64),
    upper_branch: f64,
    /// Tie rod: inner joint (fixed), outer joint at design, length, branch.
    inner: Vec3,
    outer0: Vec3,
    rod: f64,
    rod_branch: f64,
    /// Spin axis and wheel centre at design.
    spin0: Vec3,
    centre0: Vec3,
    /// d(travel)/d(lower-arm angle) at design.
    dz0: f64,
    /// Travel range it assembles over [m]; outside, the pose is
    /// extrapolated along the edge's rates.
    range: (f64, f64),
}

/// The 3D linkage solved at one lower-arm angle (left wheel's frame).
#[derive(Debug, Clone, Copy, PartialEq)]
struct SpatialState {
    theta: f64,
    /// The unsteered upright's material point at the design contact patch,
    /// and its motion per metre of travel.
    contact: Vec3,
    contact_rate: Vec3,
    /// d(contact.z)/d(theta).
    dz_dtheta: f64,
    /// Unsteered upright's turn (camber change about x, pitch about y) and
    /// the tie rod's heading change, with their rates per metre of travel.
    camber: f64,
    camber_rate: f64,
    pitch: f64,
    pitch_rate: f64,
    steer: f64,
    steer_rate: f64,
    /// d(steer)/d(rack) at a fixed travel [rad/m].
    steer_per_rack: f64,
    /// Ball joints, outer tie-rod joint, wheel centre (unsteered).
    lbj: Vec3,
    ubj: Vec3,
    outer: Vec3,
    centre: Vec3,
}

impl SpatialLinkage {
    pub fn new(h: &Hardpoints) -> Result<Self, String> {
        let (lower, upper) = (Arm::new(&h.lower)?, Arm::new(&h.upper)?);
        let (lbj0, ubj0) = (h.lower.ball_joint, h.upper.ball_joint);
        let coupler = (ubj0 - lbj0).length();
        if !(ubj0.z > lbj0.z + 0.05 && coupler > 0.05) {
            return Err("hardpoints: the upper ball joint must be over 50 mm above the lower".into());
        }
        let e0 = (ubj0 - lbj0) / coupler;
        let [inner, outer0] = h.tie_rod;
        let rod = (outer0 - inner).length();
        if rod < 0.05 {
            return Err("hardpoints: the tie rod must be longer than 50 mm".into());
        }
        if h.wheel_radius.is_nan() || h.wheel_radius <= 0.0 {
            return Err("hardpoints: wheel radius must be > 0".into());
        }
        let (sg, cg) = h.static_camber.sin_cos();
        let mut l = Self {
            lower,
            upper,
            lbj0,
            ubj0,
            coupler,
            e0,
            e0_yz: (e0.y.hypot(e0.z), e0.z.atan2(e0.y)),
            upper_branch: 1.0,
            inner,
            outer0,
            rod,
            rod_branch: 1.0,
            spin0: Vec3::new(0.0, cg, -sg),
            centre0: Vec3::new(0.0, sg, cg) * h.wheel_radius,
            dz0: 1.0,
            range: (0.0, 0.0),
        };
        // Branches: the assemblies the design position is on.
        let (a, b, c) = l.upper_equation(lbj0);
        l.upper_branch = branch_at_zero(a, b, c)?;
        let (a, b, c, _, _) = l.rod_equation(lbj0, e0, outer0 - lbj0, inner);
        l.rod_branch = branch_at_zero(a, b, c)?;
        let st = l.at(0.0, 0.0).ok_or("hardpoints: the linkage locks at ride height")?;
        if st.contact.length() > 1e-9 {
            return Err("hardpoints: the linkage does not assemble at ride height".into());
        }
        l.dz0 = st.dz_dtheta;
        // How far it moves each way, in 1 mm steps, up to 150 mm.
        let reach = |dir: f64| -> f64 {
            let mut q: f64 = 0.0;
            while q.abs() < 0.15 && l.try_solve(q + dir * 1e-3, 0.0).is_some() {
                q += dir * 1e-3;
            }
            q
        };
        l.range = (reach(-1.0), reach(1.0));
        if l.range.0 > -0.001 || l.range.1 < 0.001 {
            return Err("hardpoints: the linkage does not move from ride height".into());
        }
        Ok(l)
    }

    /// Upper ball joint at arm angle phi is `lbj` + q + r(phi), q = upper
    /// pivot - lbj; |q + r|^2 = coupler^2 is a cos phi + b sin phi = c.
    fn upper_equation(&self, lbj: Vec3) -> (f64, f64, f64) {
        let q = self.upper.pivot - lbj;
        let rr = self.upper.r0.length_squared();
        (2.0 * q.dot(self.upper.r0), 2.0 * q.dot(self.upper.b0), self.coupler * self.coupler - q.length_squared() - rr)
    }

    /// The outer joint, `m` from the lower ball joint before the upright
    /// turns psi about `u`, is `lbj` + m_par + m_perp cos psi + (u x
    /// m_perp) sin psi; the rod's length gives a cos psi + b sin psi = c.
    /// Also returns m_par and m_perp.
    fn rod_equation(&self, lbj: Vec3, u: Vec3, m: Vec3, inner: Vec3) -> (f64, f64, f64, Vec3, Vec3) {
        let m_par = u * m.dot(u);
        let m_perp = m - m_par;
        let g = lbj + m_par - inner;
        let n = u.cross(m_perp);
        let c = self.rod * self.rod - g.length_squared() - m_perp.length_squared();
        (2.0 * g.dot(m_perp), 2.0 * g.dot(n), c, m_par, m_perp)
    }

    /// Assembles the linkage at lower-arm angle `theta` with the tie rod's
    /// inner joint moved `rack` outward (the rack's travel; 0 at the rear
    /// and for a rack held still); None where it cannot (a link cannot
    /// reach) or locks (a dead centre).
    fn at(&self, theta: f64, rack: f64) -> Option<SpatialState> {
        let lbj = self.lower.at(theta);
        let (a, b, c) = self.upper_equation(lbj);
        let ubj = self.upper.at(solve_angle(a, b, c, self.upper_branch)?);
        let du = ubj - lbj;
        let u = du / du.length();
        // The unsteered upright: camber turn about x then pitch about y,
        // taking the design ball-joint axis e0 onto u. u.y fixes the
        // camber (e0.y cos c + e0.z sin c), then the pitch turns the rest.
        let (rho, beta) = self.e0_yz;
        let k = u.y / rho;
        if k.is_nan() || k.abs() > 1.0 {
            return None;
        }
        let camber = beta - k.acos();
        let w = turn_upright(self.e0, camber, 0.0);
        let pitch = (w.z * u.x - w.x * u.z).atan2(w.z * u.z + w.x * u.x);
        let unsteered = |p: Vec3| lbj + turn_upright(p - self.lbj0, camber, pitch);
        let contact = unsteered(Vec3::ZERO);

        // Velocities for a unit lower-arm rate. Upper arm rate from the
        // upright's length staying fixed.
        let v_l = self.lower.axis.cross(lbj - self.lower.pivot);
        let k_u = self.upper.axis.cross(ubj - self.upper.pivot);
        let den = k_u.dot(du);
        if den.abs() < 1e-12 {
            return None; // dead centre
        }
        let u_rate = (k_u * (v_l.dot(du) / den) - v_l) / self.coupler;
        // Unsteered turn rates: u.y' = w.z camber', then u.x' = (omega x
        // u).x with omega = pitch' y - camber' (cos pitch, 0, -sin pitch).
        let (sp, cp) = pitch.sin_cos();
        let camber_rate = u_rate.y / w.z;
        let pitch_rate = (u_rate.x + camber_rate * sp * u.y) / u.z;
        let omega = Vec3::new(-camber_rate * cp, pitch_rate, camber_rate * sp);
        let v_c = v_l + omega.cross(contact - lbj);
        if v_c.z.abs() < 1e-12 {
            return None;
        }

        // The tie rod: turn psi about u.
        let inner = self.inner + Vec3::Y * rack;
        let m = turn_upright(self.outer0 - self.lbj0, camber, pitch);
        let (a, b, c, m_par, m_perp) = self.rod_equation(lbj, u, m, inner);
        let psi = solve_angle(a, b, c, self.rod_branch)?;
        let (s, co) = psi.sin_cos();
        let outer = lbj + m_par + m_perp * co + u.cross(m_perp) * s;
        let spin = rotate(turn_upright(self.spin0, camber, pitch), u, psi);
        // The whole upright's turn rate: across u from the ball joints,
        // along u whatever keeps the rod's length.
        let across = u.cross(u_rate);
        let (arm, rod) = (outer - lbj, outer - inner);
        let den = u.cross(arm).dot(rod);
        if den.abs() < 1e-12 {
            return None; // the rod in line with the steering arm
        }
        let total = across + u * (-(v_l + across.cross(arm)).dot(rod) / den);
        let heading_rate = |da: Vec3| (spin.x * da.y - da.x * spin.y) / (spin.x * spin.x + spin.y * spin.y);
        let steer_rate = heading_rate(total.cross(spin));
        // The rack at a fixed travel turns the upright about u alone, as
        // fast as keeps the rod's length: (u x arm) . rod psi' = rod . y.
        let steer_per_rack = heading_rate(u.cross(spin) * (rod.y / den));

        let per = 1.0 / v_c.z;
        Some(SpatialState {
            theta,
            contact,
            contact_rate: v_c * per,
            dz_dtheta: v_c.z,
            camber,
            camber_rate: camber_rate * per,
            pitch,
            pitch_rate: pitch_rate * per,
            steer: (-spin.x).atan2(spin.y),
            steer_rate: steer_rate * per,
            steer_per_rack,
            lbj,
            ubj,
            outer,
            centre: unsteered(self.centre0),
        })
    }

    /// Lower-arm angle that raises the contact patch by `travel` (Newton),
    /// the rack at `rack`.
    fn try_solve(&self, travel: f64, rack: f64) -> Option<SpatialState> {
        let mut st = self.at(travel / self.dz0, rack)?;
        for _ in 0..30 {
            let err = st.contact.z - travel;
            if err.abs() < 1e-13 {
                return Some(st);
            }
            st = self.at(st.theta - err / st.dz_dtheta, rack)?;
        }
        ((st.contact.z - travel).abs() < 1e-9).then_some(st)
    }

    /// As `try_solve`, extrapolated along the end's rates past the range.
    /// The rack must be within the travel checked at load
    /// ([`SpatialLinkage::check_rack`]).
    fn solve(&self, travel: f64, rack: f64) -> SpatialState {
        // A non-finite travel (a blown-up step) solves at ride height and
        // propagates through `beyond` rather than panicking on the physics
        // thread; likewise a non-finite rack solves centred.
        let q = if travel.is_finite() { travel.clamp(self.range.0, self.range.1) } else { 0.0 };
        let rack = if rack.is_finite() { rack } else { 0.0 };
        let mut st = self.try_solve(q, rack).unwrap_or_else(|| self.solve_past_rack(q, rack));
        let beyond = travel - q;
        if beyond != 0.0 {
            let shift = st.contact_rate * beyond;
            st.contact += shift;
            st.camber += st.camber_rate * beyond;
            st.pitch += st.pitch_rate * beyond;
            st.steer += st.steer_rate * beyond;
            // Drawing only: the upright moves with the patch.
            st.lbj += shift;
            st.ubj += shift;
            st.outer += shift;
            st.centre += shift;
        }
        st
    }

    /// The rack past where the tie rod can follow it (a linkage changed
    /// after the load-time [`SpatialLinkage::check_rack`], APE-257), rather
    /// than a panic on the physics thread. Towards that edge the rod and
    /// the steering arm come into line, a dead centre where the steer per
    /// metre of rack (and of travel) grows without bound, so the rack is
    /// held as at an end stop where the rod still steers the wheel at most
    /// twice as fast as on centre (bisection from centre, which assembles
    /// all through the travel): the steer stays there and no longer
    /// follows the rack (`steer_per_rack` 0).
    #[cold]
    fn solve_past_rack(&self, travel: f64, rack: f64) -> SpatialState {
        let mut st = self
            .try_solve(travel, 0.0)
            .or_else(|| self.try_solve(0.0, 0.0))
            .expect("the linkage assembles at ride height (checked at load)");
        let (q, centre) = (st.contact.z, st.steer_per_rack);
        let (mut ok, mut bad) = (0.0, rack);
        for _ in 0..40 {
            let mid = 0.5 * (ok + bad);
            match self.try_solve(q, mid).filter(|s| s.steer_per_rack * centre > 0.0 && s.steer_per_rack.abs() <= 2.0 * centre.abs()) {
                Some(s) => (ok, st) = (mid, s),
                None => bad = mid,
            }
        }
        st.steer_per_rack = 0.0;
        st
    }

    /// Checks the rack can move `span` [m] each way from centre at every
    /// travel the linkage reaches: the tie rod assembles, and steers the
    /// same way per metre of rack all through (it does not reach a dead
    /// centre with the steering arm).
    pub fn check_rack(&self, span: f64) -> Result<(), String> {
        let centre = self.solve(0.0, 0.0).steer_per_rack;
        let (lo, hi) = self.range;
        let n = ((hi - lo) / 0.005).ceil() as usize;
        for k in 0..=n {
            let q = lo + (hi - lo) * k as f64 / n as f64;
            for j in -10..=10 {
                let rack = span * f64::from(j) / 10.0;
                let ok = self.try_solve(q, rack).is_some_and(|st| st.steer_per_rack * centre > 0.0);
                if !ok {
                    return Err(format!(
                        "the tie rod cannot follow the rack {:+.1} mm from centre at {:+.0} mm of travel \
                         (it needs {:.1} mm each way at the lock)",
                        rack * 1e3,
                        q * 1e3,
                        span * 1e3
                    ));
                }
            }
        }
        Ok(())
    }

    /// The linear model's values at ride height for this (left) corner of
    /// the `front` or rear axle of `track`.
    pub fn ride_height_values(&self, front: bool, track: f64) -> RideHeightValues {
        let st = self.solve(0.0, 0.0);
        let toward_middle = if front { -1.0 } else { 1.0 };
        let sv = toward_middle / st.pitch_rate;
        RideHeightValues {
            roll_centre_height: st.contact_rate.y * 0.5 * track,
            fv_swing_arm_length: -1.0 / st.camber_rate,
            sv_swing_arm_length: sv,
            sv_ic_height: -toward_middle * st.contact_rate.x * sv,
            bump_steer: -st.steer_rate,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn axle() -> AxleGeometry {
        AxleGeometry {
            track: 1.3,
            roll_centre_height: 0.05,
            fv_swing_arm_length: 2.0,
            sv_swing_arm_length: 3.0,
            sv_ic_height: 0.12,
            bump_steer: 0.01,
            linkage: None,
            hardpoints: None,
        }
    }

    fn with_linkage() -> AxleGeometry {
        AxleGeometry {
            linkage: Some(LinkageGeometry {
                ball_joint_heights: [0.12, 0.36],
                arm_lengths: [0.48, 0.36],
                axis_inclination: 9f64.to_radians(),
                axis_offset: 0.025,
                static_camber: -1.5f64.to_radians(),
                wheel_radius: 0.26,
                axis_caster: 7f64.to_radians(),
                axis_trail: 0.02,
                tie_rod: None,
                pivot_sweep: [0.0; 2],
            }),
            ..axle()
        }
    }

    /// Rotating a point about `ic` (in a plane) by a small angle that raises
    /// `point` by `dz`; returns the point's horizontal motion per unit dz.
    fn horizontal_per_bump(point: (f64, f64), ic: (f64, f64)) -> f64 {
        let (dh, dz) = (point.0 - ic.0, point.1 - ic.1);
        // Velocity of a rotation is perpendicular to (dh, dz): (-dz, dh).
        -dz / dh
    }

    #[test]
    fn contact_patch_rotates_about_the_instant_centres() {
        let a = axle();
        for (front, left) in [(true, true), (true, false), (false, true), (false, false)] {
            let k = a.corner(front, left);
            let side = if left { 1.0 } else { -1.0 };
            // Front view, coordinate y: contact at side * t/2, IC inboard.
            let y_c = side * 0.5 * a.track;
            let ic = (y_c - side * a.fv_swing_arm_length, a.fv_ic_height());
            assert!((k.contact_rate.y - horizontal_per_bump((y_c, 0.0), ic)).abs() < 1e-12);
            // Side view, coordinate x relative to the wheel.
            let ic_x = if front { -a.sv_swing_arm_length } else { a.sv_swing_arm_length };
            assert!((k.contact_rate.x - horizontal_per_bump((0.0, 0.0), (ic_x, a.sv_ic_height))).abs() < 1e-12);
            // Bump moves the patch outward.
            assert!(k.contact_rate.y * side > 0.0);
        }
    }

    #[test]
    fn roll_centre_is_where_the_force_line_crosses_the_centreline() {
        let a = axle();
        let k = a.corner(true, true);
        // The line from the contact patch through the IC is perpendicular to
        // the patch's motion (contact_rate.y outward per 1 up), so it rises
        // contact_rate.y per metre inboard: (t/2) * contact_rate.y at the
        // centreline.
        let rc = 0.5 * a.track * k.contact_rate.y;
        assert!((rc - a.roll_centre_height).abs() < 1e-12);
        let (l, r) = (k.pose(0.0), a.corner(true, false).pose(0.0));
        let (y, z) = roll_centre(a.track, &l, &r).unwrap();
        assert!(y.abs() < 1e-12 && (z - a.roll_centre_height).abs() < 1e-12);
    }

    #[test]
    fn bump_leans_the_top_of_the_wheel_inboard_and_toes_in() {
        let a = axle();
        let (l, r) = (a.corner(true, true), a.corner(true, false));
        // ISO: negative inclination leans the top towards -y (inboard on the left).
        assert!(l.camber_rate < 0.0 && r.camber_rate > 0.0);
        // Toe-in: the left wheel steers right, the right wheel steers left.
        assert!(l.steer_rate < 0.0 && r.steer_rate > 0.0);
    }

    #[test]
    fn anti_percentages_from_side_view_geometry() {
        let mut a = axle();
        // 100 % anti-dive at 60 % front brakes, h = 0.3, L = 2.3.
        a.sv_ic_height = a.sv_swing_arm_length * 0.3 / 2.3 / 0.6;
        assert!((a.anti_brake(0.6, 0.3, 2.3) - 1.0).abs() < 1e-12);
        a.sv_ic_height = 0.26;
        assert!(a.anti_squat(0.26, 0.3, 2.3).abs() < 1e-12, "IC at hub height: no anti-squat");
    }

    /// At ride height the linkage moves exactly as the linear model: same
    /// instant centres, so the same rates.
    #[test]
    fn linkage_matches_the_linear_model_at_ride_height() {
        let (lin, non) = (axle(), with_linkage());
        for (front, left) in [(true, true), (true, false), (false, true), (false, false)] {
            let (a, b) = (lin.corner(front, left).pose(0.0), non.corner(front, left).pose(0.0));
            assert!(b.contact.length() < 1e-12, "{:?}", b.contact);
            assert!((a.contact_rate - b.contact_rate).length() < 1e-9, "{:?} vs {:?}", a.contact_rate, b.contact_rate);
            assert!((a.camber_rate - b.camber_rate).abs() < 1e-9);
            assert!((a.pitch_rate - b.pitch_rate).abs() < 1e-12);
            assert_eq!(a.steer, b.steer);
        }
        assert!(non.validate(true).is_ok());
    }

    /// The pose's rates are the derivatives of its positions, everywhere.
    #[test]
    fn pose_rates_are_the_derivatives() {
        let a = with_linkage();
        for (front, left) in [(true, true), (false, false)] {
            let k = a.corner(front, left);
            for q in [-0.06, -0.03, -0.01, 0.0, 0.015, 0.04, 0.07] {
                let h = 1e-6;
                let (lo, mid, hi) = (k.pose(q - h), k.pose(q), k.pose(q + h));
                assert!((mid.contact.z - q).abs() < 1e-12);
                let fd = (hi.contact - lo.contact) / (2.0 * h);
                assert!((fd - mid.contact_rate).length() < 1e-6, "q {q}: {fd:?} vs {:?}", mid.contact_rate);
                assert!(((hi.camber - lo.camber) / (2.0 * h) - mid.camber_rate).abs() < 1e-6, "q {q}");
                assert!(((hi.pitch - lo.pitch) / (2.0 * h) - mid.pitch_rate).abs() < 1e-6, "q {q}");
            }
        }
    }

    /// The force line from the solved rates goes through the instant centre
    /// found from the wishbones themselves (where their lines cross).
    #[test]
    fn force_line_runs_through_the_wishbone_instant_centre() {
        let a = with_linkage();
        let k = a.corner(true, false);
        for q in [-0.05, 0.0, 0.03, 0.06] {
            let p = k.pose(q);
            let (icy, icz) = k.fv_instant_centre(q).unwrap();
            // Line through the contact patch, perpendicular to (J.y, 1).
            let (dy, dz) = (icy - p.contact.y, icz - p.contact.z);
            assert!((dy * p.contact_rate.y + dz).abs() < 1e-9 * (dy * dy + dz * dz).sqrt(), "q {q}");
        }
    }

    /// Away from ride height the curves bend: camber gain grows in bump
    /// (short upper arm), the roll centre drops as the body settles and
    /// moves sideways in roll. Near ride height the linear model holds.
    #[test]
    fn curves_have_shape_and_the_roll_centre_migrates() {
        let (lin, non) = (axle(), with_linkage());
        let (k, kl) = (non.corner(true, true), lin.corner(true, true));
        let gain = |q: f64| k.pose(q).camber_rate;
        assert!(gain(0.04) < gain(0.0) && gain(0.0) < gain(-0.04), "{} {} {}", gain(-0.04), gain(0.0), gain(0.04));
        for q in [-0.01, 0.01] {
            let d = (k.pose(q).camber - kl.pose(q).camber).to_degrees();
            assert!(d.abs() < 0.01, "q {q}: {d} deg from linear");
        }
        // Heave: both sides the same travel. Height above the ground, which
        // sits at the contact patches (z = travel in the body frame).
        let r = non.corner(true, false);
        let rc = |q: f64| roll_centre(non.track, &k.pose(q), &r.pose(q)).unwrap();
        assert!(rc(0.0).0.abs() < 1e-12 && (rc(0.0).1 - non.roll_centre_height).abs() < 1e-9);
        let (down, up) = (rc(0.03).1 - 0.03, rc(-0.03).1 + 0.03);
        println!("heave +-30 mm: roll centre {down} / {up} m above the ground");
        assert!(down < non.roll_centre_height && up > non.roll_centre_height, "{down} {up}");
        // Roll: left side up (rebound), right side down (bump), a left
        // turn. The centre moves off the centreline.
        let rolled = roll_centre(non.track, &k.pose(-0.02), &r.pose(0.02)).unwrap();
        assert!(rolled.0.abs() > 0.01, "{rolled:?}");
        let linear = roll_centre(lin.track, &kl.pose(-0.02), &lin.corner(true, false).pose(0.02)).unwrap();
        println!("rolled 20 mm: linkage {rolled:?}, linear {linear:?}");
        assert!((rolled.0 - linear.0).abs() > 0.01, "{rolled:?} vs linear {linear:?}");
    }

    #[test]
    fn side_view_rotates_exactly_about_the_instant_centre() {
        let a = with_linkage();
        let k = a.corner(true, true);
        let (x_ic, h) = (-a.sv_swing_arm_length, a.sv_ic_height);
        for q in [-0.05, 0.05] {
            let p = k.pose(q);
            // The contact patch stays at its design distance from the IC.
            let d0 = x_ic.hypot(h);
            let d = (p.contact.x - x_ic).hypot(p.contact.z - h);
            assert!((d - d0).abs() < 1e-12);
            // Pitch about +y: nose down is positive; front bump pitches the
            // top of the upright rearward.
            assert!(p.pitch * q < 0.0);
        }
    }

    /// The drawing accessor: rigid arms, the wheel centre a radius from the
    /// patch, mirrored on the right, moving with the travel.
    #[test]
    fn linkage_points_keep_the_arm_lengths_and_follow_the_travel() {
        let a = with_linkage();
        let g = a.linkage.unwrap();
        let d = |p: (f64, f64), q: (f64, f64)| (p.0 - q.0).hypot(p.1 - q.1);
        for left in [true, false] {
            let k = a.corner(true, left);
            let side = if left { 1.0 } else { -1.0 };
            let rest = k.linkage_points(0.0).unwrap();
            for travel in [-0.07, -0.02, 0.0, 0.03, 0.07, 0.2] {
                let p = k.linkage_points(travel).unwrap();
                assert_eq!(p.lower_pivot, rest.lower_pivot, "chassis pivots are fixed");
                if travel.abs() < 0.1 {
                    assert!((d(p.lower_pivot, p.lower_ball_joint) - g.arm_lengths[0]).abs() < 1e-9);
                    assert!((d(p.upper_pivot, p.upper_ball_joint) - g.arm_lengths[1]).abs() < 1e-9);
                }
                let pose = k.pose(travel);
                assert!((d(p.wheel_centre, (pose.contact.y, pose.contact.z)) - g.wheel_radius).abs() < 1e-9);
                // Pivots inboard of the ball joints; joints rise with bump.
                assert!(side * (p.lower_ball_joint.0 - p.lower_pivot.0) > 0.3);
                assert!((p.lower_ball_joint.1 - rest.lower_ball_joint.1 - travel).abs() < 0.02 + 0.1 * travel.abs());
            }
        }
        assert!(a.corner(true, true).linkage_points(0.0).is_some());
        assert!(axle().corner(true, true).linkage_points(0.0).is_none(), "linear model: no linkage");
    }

    #[test]
    fn bump_stop_is_progressive_and_continuous() {
        let b = BumpStop { gap: 0.02, rate: 50000.0, progression: 0.01, hysteresis: 0.0, damping: 0.0 };
        assert_eq!(b.force(0.02), 0.0);
        assert_eq!(b.force(-0.1), 0.0);
        assert!((b.stiffness(0.02 + 1e-9) - 50000.0).abs() < 1.0);
        assert!((b.stiffness(0.03) - 100000.0).abs() < 1e-6, "doubles at the progression");
        for x in [0.001, 0.01, 0.029, 0.03, 0.031, 0.05] {
            let h = 1e-7;
            let fd = (b.force(0.02 + x + h) - b.force(0.02 + x - h)) / (2.0 * h);
            assert!((fd / b.stiffness(0.02 + x) - 1.0).abs() < 1e-5, "x {x}: {fd} vs {}", b.stiffness(0.02 + x));
        }
        assert_eq!(b.stiffness(0.2), 500000.0);
    }

    #[test]
    fn droop_limit_only_pulls() {
        let d = DroopLimit { droop: 0.03 };
        assert_eq!(d.force(-0.02, -1.0), 0.0);
        assert!(d.force(-0.032, 0.0) < -900.0);
        // Moving back out fast: the damping would push, so it lets go.
        assert_eq!(d.force(-0.0301, 2.0), 0.0);
    }

    // ------------------------------------------------------ 3D (APE-73)

    /// The test linkage with a tie rod behind the axle (rear steer), so it
    /// is solved in 3D.
    fn with_tie_rod() -> AxleGeometry {
        let mut a = with_linkage();
        a.linkage.as_mut().unwrap().tie_rod =
            Some(TieRodGeometry { outer: Vec3::new(-0.08, -0.10, 0.17), inner: (-0.08, -0.47) });
        a
    }

    const CORNERS: [(bool, bool); 4] = [(true, true), (true, false), (false, true), (false, false)];

    /// Built from the linear model, the 3D linkage moves exactly as it at
    /// ride height: contact patch, camber, pitch and bump steer rates.
    #[test]
    fn spatial_linkage_matches_the_linear_model_at_ride_height() {
        let (lin, sp) = (axle(), with_tie_rod());
        for (front, left) in CORNERS {
            let k = sp.corner(front, left);
            assert!(k.is_spatial() && k.is_linkage());
            let (a, b) = (lin.corner(front, left).pose(0.0), k.pose(0.0));
            assert!(b.contact.length() < 1e-12, "{:?}", b.contact);
            assert!((a.contact_rate - b.contact_rate).length() < 1e-9, "{:?} vs {:?}", a.contact_rate, b.contact_rate);
            assert!((a.camber_rate - b.camber_rate).abs() < 1e-9, "{} vs {}", a.camber_rate, b.camber_rate);
            assert!((a.pitch_rate - b.pitch_rate).abs() < 1e-9, "{} vs {}", a.pitch_rate, b.pitch_rate);
            assert!((a.steer_rate - b.steer_rate).abs() < 1e-9, "{} vs {}", a.steer_rate, b.steer_rate);
            assert!(b.steer.abs() < 1e-12 && b.camber.abs() < 1e-12 && b.pitch.abs() < 1e-12);
            // So the anti percentages and the side-view IC are the linear ones.
            let ic = b.sv_instant_centre().unwrap();
            let x_ic = if front { -lin.sv_swing_arm_length } else { lin.sv_swing_arm_length };
            assert!((ic.0 - x_ic).abs() < 1e-7 && (ic.1 - lin.sv_ic_height).abs() < 1e-9, "{ic:?}");
            assert!((b.anti_brake(front, 0.6, 0.3, 2.4) - lin.anti_brake(0.6, 0.3, 2.4)).abs() < 1e-8);
            assert!((b.anti_squat(front, 0.27, 0.3, 2.4) - lin.anti_squat(0.27, 0.3, 2.4)).abs() < 1e-8);
            let v = sp.corner(front, true).spatial.unwrap().ride_height_values(front, sp.track);
            assert!((v.roll_centre_height - lin.roll_centre_height).abs() < 1e-9 && (v.sv_ic_height - lin.sv_ic_height).abs() < 1e-9);
            assert!((v.bump_steer - lin.bump_steer).abs() < 1e-9 && (v.fv_swing_arm_length - lin.fv_swing_arm_length).abs() < 1e-7);
        }
        assert!(sp.validate(true).is_ok() && sp.validate(false).is_ok());
    }

    /// The pose's rates are the derivatives of its positions, everywhere,
    /// and the right side mirrors the left.
    #[test]
    fn spatial_pose_rates_are_the_derivatives() {
        let a = with_tie_rod();
        for front in [true, false] {
            let (k, r) = (a.corner(front, true), a.corner(front, false));
            for q in [-0.06, -0.03, -0.01, 0.0, 0.015, 0.04, 0.07] {
                let h = 1e-6;
                let (lo, mid, hi) = (k.pose(q - h), k.pose(q), k.pose(q + h));
                let d = |f: fn(&CornerPose) -> f64| (f(&hi) - f(&lo)) / (2.0 * h);
                let fd = (hi.contact - lo.contact) / (2.0 * h);
                assert!((fd - mid.contact_rate).length() < 1e-6, "q {q}: {fd:?} vs {:?}", mid.contact_rate);
                assert!((d(|p| p.camber) - mid.camber_rate).abs() < 1e-6, "q {q}");
                assert!((d(|p| p.pitch) - mid.pitch_rate).abs() < 1e-6, "q {q}");
                assert!((d(|p| p.steer) - mid.steer_rate).abs() < 1e-6, "q {q}: {} vs {}", d(|p| p.steer), mid.steer_rate);
                let m = r.pose(q);
                assert!((m.contact.y + mid.contact.y).abs() < 1e-15 && m.contact.x == mid.contact.x);
                assert!(m.camber == -mid.camber && m.steer == -mid.steer && m.pitch == mid.pitch);
            }
        }
    }

    /// Moving the rack (APE-223): the steer's rate with the rack is its
    /// derivative, and with travel at a fixed rack too; the unsteered
    /// upright (patch, camber, pitch) does not move with the rack; the
    /// right corner is the left mirrored (rack to the left steers both
    /// wheels the same way); the rack centred is the plain pose.
    #[test]
    fn rack_steers_the_wheel_about_the_ball_joints() {
        let a = with_tie_rod();
        let (k, r) = (a.corner(true, true), a.corner(true, false));
        k.check_rack(0.03).unwrap();
        // Rack behind the axle (outer x < 0): moving it left pulls the
        // arms' back ends left, so the wheels steer right.
        assert!(k.pose(0.0).steer_per_rack < -1.0, "{}", k.pose(0.0).steer_per_rack);
        for q in [-0.05, 0.0, 0.03] {
            assert_eq!(k.pose_with_rack(q, 0.0), k.pose(q));
            for x in [-0.025, -0.01, 0.004, 0.02] {
                let h = 1e-6;
                let mid = k.pose_with_rack(q, x);
                let by_rack = (k.pose_with_rack(q, x + h).steer - k.pose_with_rack(q, x - h).steer) / (2.0 * h);
                assert!((by_rack - mid.steer_per_rack).abs() < 1e-6, "q {q} x {x}: {by_rack} vs {}", mid.steer_per_rack);
                let by_travel = (k.pose_with_rack(q + h, x).steer - k.pose_with_rack(q - h, x).steer) / (2.0 * h);
                assert!((by_travel - mid.steer_rate).abs() < 1e-6, "q {q} x {x}: {by_travel} vs {}", mid.steer_rate);
                let plain = k.pose(q);
                assert!((mid.contact - plain.contact).length() < 1e-15 && mid.camber == plain.camber && mid.pitch == plain.pitch);
                assert!(mid.steer.signum() == -x.signum() && mid.steer.abs() > 0.5 * x.abs());
                let m = r.pose_with_rack(q, -x);
                assert!((m.steer + mid.steer).abs() < 1e-15 && m.steer_per_rack == mid.steer_per_rack);
            }
        }
        // Past where the rod can follow: an error, not a panic later.
        assert!(k.check_rack(0.5).is_err());
        assert!(a.corner(true, true).pose(0.0).steer_per_rack != 0.0 && axle().corner(true, true).check_rack(0.01).is_err());
    }

    /// The rack past where the tie rod can follow (a linkage changed after
    /// the load check, APE-257): no panic; the rack holds where the rod
    /// still steers the wheel at most twice as fast as on centre, the steer
    /// there and no longer following the rack, and the unsteered upright
    /// is the plain pose.
    #[test]
    fn rack_past_the_rod_holds_instead_of_panicking() {
        let k = with_tie_rod().corner(true, true);
        assert!(k.check_rack(0.5).is_err());
        for q in [-0.04, 0.0, 0.03] {
            let plain = k.pose(q);
            for dir in [-1.0, 1.0] {
                let past = k.pose_with_rack(q, dir * 0.5);
                let further = k.pose_with_rack(q, dir * 0.6);
                assert!(past.steer.is_finite() && past.steer_rate.is_finite() && past.steer_per_rack == 0.0, "{past:?}");
                assert!((past.steer - further.steer).abs() < 1e-9, "{} vs {}", past.steer, further.steer);
                // Turned the way the rack turns it, further than the last
                // rack position checked to assemble.
                let inside = k.pose_with_rack(q, dir * 0.02);
                assert!((past.steer - plain.steer) * (inside.steer - plain.steer) > 0.0);
                assert!((past.steer - plain.steer).abs() > (inside.steer - plain.steer).abs(), "q {q}: {} vs {}", past.steer, inside.steer);
                assert!((past.contact - plain.contact).length() < 1e-9 && (past.camber - plain.camber).abs() < 1e-12);
            }
        }
    }

    /// The links keep their lengths as the wheel moves: wishbones (ball
    /// joint to pivot axis), upright (ball joint to ball joint), tie rod.
    #[test]
    fn spatial_links_stay_rigid() {
        let a = with_tie_rod();
        let h = a.hardpoints(true).unwrap().unwrap();
        let l = SpatialLinkage::new(&h).unwrap();
        let to_axis = |w: &Wishbone, p: Vec3| {
            let e = (w.front - w.rear) / (w.front - w.rear).length();
            (p - w.rear - e * (p - w.rear).dot(e)).length()
        };
        let len0 = [to_axis(&h.lower, h.lower.ball_joint), to_axis(&h.upper, h.upper.ball_joint)];
        let rod0 = (h.tie_rod[1] - h.tie_rod[0]).length();
        for q in [-0.08, -0.03, 0.02, 0.05, 0.08] {
            let st = l.solve(q, 0.0);
            assert!((st.contact.z - q).abs() < 1e-12);
            assert!((to_axis(&h.lower, st.lbj) - len0[0]).abs() < 1e-12);
            assert!((to_axis(&h.upper, st.ubj) - len0[1]).abs() < 1e-12);
            assert!(((st.ubj - st.lbj).length() - l.coupler).abs() < 1e-12);
            assert!(((st.outer - h.tie_rod[0]).length() - rod0).abs() < 1e-12, "q {q}");
            // The wheel is rigid on the upright: centre a radius above the
            // (unsteered) contact patch's material point.
            assert!(((st.centre - st.contact).length() - h.wheel_radius).abs() < 1e-12);
        }
    }

    /// Hardpoints given directly move exactly as the same points built
    /// from the linear model, and pass the ride-height check; points that
    /// disagree with the linear values are refused with what they give.
    #[test]
    fn given_hardpoints_are_the_same_linkage() {
        let built = with_tie_rod();
        for front in [true, false] {
            let given = AxleGeometry { linkage: None, hardpoints: built.hardpoints(front).unwrap(), ..built };
            assert!(given.validate(front).is_ok(), "{:?}", given.validate(front));
            for q in [-0.05, 0.0, 0.03] {
                assert_eq!(given.corner(front, false).pose(q), built.corner(front, false).pose(q));
            }
            let off = AxleGeometry { roll_centre_height: built.roll_centre_height + 0.01, ..given };
            let e = off.validate(front).unwrap_err();
            assert!(e.contains("roll_centre_height = 0.0500"), "{e}");
        }
        // A tie rod that cannot reach its outer joint does not assemble.
        let mut h = built.hardpoints(true).unwrap().unwrap();
        h.tie_rod[0].z += 0.3;
        h.tie_rod[0].y += 0.3;
        let short = Hardpoints { tie_rod: [h.tie_rod[1] + Vec3::new(0.0, 0.0, 0.01), h.tie_rod[1]], ..h };
        assert!(SpatialLinkage::new(&short).is_err());
    }

    /// With pivot axes inclined in side view the side-view IC moves with
    /// the wheel instead of staying put, so anti-dive changes with travel
    /// differently from the fixed-IC model; the steering axis (caster)
    /// follows the upright's pitch.
    #[test]
    fn side_view_instant_centre_moves_with_travel() {
        let (fixed, sp) = (with_linkage(), with_tie_rod());
        let (kf, ks) = (fixed.corner(true, true), sp.corner(true, true));
        let anti = |k: &CornerKinematics, q: f64| k.pose(q).anti_brake(true, 0.6, 0.3, 2.4);
        let ic = |k: &CornerKinematics, q: f64| k.pose(q).sv_instant_centre().unwrap();
        for q in [-0.04, 0.04] {
            // Fixed model: the IC stays where it is.
            assert!((ic(&kf, q).0 + fixed.sv_swing_arm_length).abs() < 1e-9 && (ic(&kf, q).1 - fixed.sv_ic_height).abs() < 1e-9);
            let (moved, a) = (ic(&ks, q), anti(&ks, q));
            println!("travel {q}: 3D side-view IC {moved:?}, anti-dive {a:.4} (fixed IC {:.4})", anti(&kf, q));
            assert!((moved.1 - fixed.sv_ic_height).abs() > 1e-3, "{moved:?}");
            assert!((a - anti(&kf, q)).abs() > 1e-3);
            assert!(ks.pose(q).pitch * q < 0.0, "front bump pitches the top of the upright rearward");
        }
    }

    /// Plan-view sweep (APE-237): the built linkage still moves exactly as
    /// the linear model at ride height, its links stay rigid and its rates
    /// are the derivatives; away from it the anti percentages bend. Front
    /// pivots inboard (positive sweep): anti-dive falls in bump and rises
    /// in droop, where unswept axes hold it within ~1 %; the opposite
    /// sweep bends it the other way.
    #[test]
    fn swept_pivots_bend_the_anti_curves() {
        let swept = |deg: f64| {
            let mut a = with_tie_rod();
            a.linkage.as_mut().unwrap().pivot_sweep = [deg.to_radians(); 2];
            a
        };
        let (lin, flat, fwd, back) = (axle(), with_tie_rod(), swept(5.0), swept(-5.0));
        for (front, left) in CORNERS {
            let (a, b) = (lin.corner(front, left).pose(0.0), fwd.corner(front, left).pose(0.0));
            assert!((a.contact_rate - b.contact_rate).length() < 1e-9, "{:?} vs {:?}", a.contact_rate, b.contact_rate);
            assert!((a.camber_rate - b.camber_rate).abs() < 1e-9 && (a.pitch_rate - b.pitch_rate).abs() < 1e-9);
            assert!((a.steer_rate - b.steer_rate).abs() < 1e-9);
        }
        let h = fwd.hardpoints(true).unwrap().unwrap();
        for w in [&h.lower, &h.upper] {
            let d = w.front - w.rear;
            let sweep = (-d.y).atan2(d.x).to_degrees();
            assert!(sweep > 4.0 && sweep < 7.0, "plan-view sweep {sweep} deg");
        }
        let anti = |a: &AxleGeometry, q: f64| a.corner(true, true).pose(q).anti_brake(true, 0.6, 0.3, 2.4);
        let bend = |a: &AxleGeometry| (anti(a, 0.04) - anti(a, -0.04)) / anti(a, 0.0);
        println!("anti-dive -40 / 0 / +40 mm: unswept {:.4} {:.4} {:.4}, +5 deg {:.4} {:.4} {:.4}, -5 deg {:.4} {:.4} {:.4}",
            anti(&flat, -0.04), anti(&flat, 0.0), anti(&flat, 0.04),
            anti(&fwd, -0.04), anti(&fwd, 0.0), anti(&fwd, 0.04),
            anti(&back, -0.04), anti(&back, 0.0), anti(&back, 0.04));
        assert!(bend(&flat).abs() < 0.02, "unswept {}", bend(&flat));
        assert!(bend(&fwd) < -0.1 && bend(&back) > 0.1, "{} {}", bend(&fwd), bend(&back));
        // Still a rigid, consistent linkage.
        let k = fwd.corner(true, false);
        for q in [-0.05, 0.0, 0.04] {
            let e = 1e-6;
            let (lo, mid, hi) = (k.pose(q - e), k.pose(q), k.pose(q + e));
            assert!(((hi.contact - lo.contact) / (2.0 * e) - mid.contact_rate).length() < 1e-6, "q {q}");
            assert!(((hi.pitch - lo.pitch) / (2.0 * e) - mid.pitch_rate).abs() < 1e-6, "q {q}");
            assert!(((hi.steer - lo.steer) / (2.0 * e) - mid.steer_rate).abs() < 1e-6, "q {q}");
        }
        assert!(fwd.validate(true).is_ok() && fwd.validate(false).is_ok());
        assert!(swept(40.0).hardpoints(true).is_err());
        // No sweep: the very same points as before.
        assert_eq!(swept(0.0).hardpoints(true).unwrap(), flat.hardpoints(true).unwrap());
    }

    /// Compliance (APE-237): a lateral force pushing a tire inboard toes it
    /// out and leans its top out, a braking force toes it out; the right
    /// wheel mirrors the left; nothing without compliance.
    #[test]
    fn compliance_yields_to_the_tire_forces() {
        let c = Compliance { lateral_toe_deg_per_kn: 0.1, braking_toe_deg_per_kn: 0.05, lateral_camber_deg_per_kn: 0.2 };
        // Left wheel, 2 kN to the right (inboard): toe-out = steer left.
        let (steer, camber) = c.deflection(true, 0.0, -2000.0);
        assert!((steer.to_degrees() - 0.2).abs() < 1e-12 && (camber.to_degrees() - 0.4).abs() < 1e-12, "{steer} {camber}");
        let (rs, rc) = c.deflection(false, 0.0, 2000.0);
        assert!((rs + steer).abs() < 1e-15 && (rc + camber).abs() < 1e-15);
        // Braking 3 kN (fx < 0): toe-out 0.15 deg, no camber.
        let (bs, bc) = c.deflection(true, -3000.0, 0.0);
        assert!((bs.to_degrees() - 0.15).abs() < 1e-12 && bc == 0.0);
        assert!(c.deflection(false, -3000.0, 0.0).0 < 0.0, "right wheel toes out to the right");
        assert_eq!(Compliance::default().deflection(true, -3000.0, 2000.0), (0.0, 0.0));
        assert!(Compliance::default().is_zero() && !c.is_zero());
        assert!(Compliance { lateral_toe_deg_per_kn: 2.0, ..c }.validate().is_err());
    }

    /// Rubber damping (APE-237): nothing off the rubber, fades in over its
    /// first 2 mm (no step as it touches), then the rate times its
    /// stiffening; nothing without damping.
    #[test]
    fn rubber_damping_fades_in_and_stiffens() {
        let b = BumpStop { gap: 0.02, rate: 30000.0, progression: 0.008, hysteresis: 0.15, damping: 60.0 };
        assert_eq!(b.damping_force(0.019, 1.0), 0.0);
        assert!(b.damping_force(0.0201, 1.0) < 0.06 * 60.0, "{}", b.damping_force(0.0201, 1.0));
        assert!((b.damping_force(0.022, 1.0) - 60.0 * b.stiffness(0.022) / b.rate).abs() < 1e-9);
        assert!((b.damping_force(0.028, -0.5) + 0.5 * 120.0).abs() < 1e-9, "doubles at the progression");
        assert_eq!(BumpStop { damping: 0.0, ..b }.damping_force(0.03, 1.0), 0.0);
        assert!(BumpStop { damping: -1.0, ..b }.validate().is_err() && b.validate().is_ok());
    }

    /// The bump-steer curve: zero rate at ride height for zero linear bump
    /// steer, but it bends away from it, and moving the rack's end changes
    /// how.
    #[test]
    fn tie_rod_gives_a_bump_steer_curve() {
        let mut a = with_tie_rod();
        a.bump_steer = 0.0;
        let k = a.corner(true, true);
        assert!(k.pose(0.0).steer_rate.abs() < 1e-12);
        let toe = |k: &CornerKinematics, q: f64| k.pose(q).steer.to_degrees();
        let curve: Vec<f64> = [-0.04, -0.02, 0.02, 0.04].iter().map(|&q| toe(&k, q)).collect();
        println!("bump steer at -40/-20/+20/+40 mm: {curve:?} deg");
        assert!(curve.iter().any(|t| t.abs() > 1e-3), "{curve:?}");
        // A shorter rod (rack end further out) bends it the other way.
        a.linkage.as_mut().unwrap().tie_rod.as_mut().unwrap().inner.1 = -0.30;
        let k2 = a.corner(true, true);
        let bend = |k: &CornerKinematics| toe(k, 0.04) + toe(k, -0.04);
        assert!(bend(&k) * bend(&k2) < 0.0 || (bend(&k) - bend(&k2)).abs() > 0.02, "{} {}", bend(&k), bend(&k2));
    }

    /// The force line through the contact patch goes through the
    /// front-view IC the 3D linkage reports, and the drawing's points ride
    /// with the wheel.
    #[test]
    fn spatial_front_view_ic_and_drawing() {
        let a = with_tie_rod();
        for left in [true, false] {
            let k = a.corner(true, left);
            let rest = k.linkage_points(0.0).unwrap();
            for q in [-0.05, 0.0, 0.03, 0.06] {
                let p = k.pose(q);
                let (icy, icz) = k.fv_instant_centre(q).unwrap();
                let (dy, dz) = (icy - p.contact.y, icz - p.contact.z);
                assert!((dy * p.contact_rate.y + dz).abs() < 1e-9 * dy.hypot(dz), "q {q}");
                let lp = k.linkage_points(q).unwrap();
                assert_eq!(lp.lower_pivot, rest.lower_pivot);
                assert!(((lp.wheel_centre.0 - p.contact.y).hypot(lp.wheel_centre.1 - p.contact.z) - 0.26).abs() < 2e-3);
            }
        }
        // At ride height the front-view IC is the linear model's.
        let (icy, icz) = a.corner(true, true).fv_instant_centre(0.0).unwrap();
        assert!((icy + a.fv_swing_arm_length).abs() < 1e-9 && (icz - a.fv_ic_height()).abs() < 1e-9);
    }

    // --------------------------------------------- bump-rubber hysteresis

    /// Squash a rubber from `gap` to `gap + depth` and back in `n` equal
    /// steps; returns the work done on it squashing and given back [J].
    fn rubber_loop(b: &BumpStop, depth: f64, n: usize) -> (f64, f64) {
        let (mut h, mut q, mut f) = (0.0, b.gap, 0.0);
        let (mut put, mut back) = (0.0, 0.0);
        for k in 1..=2 * n {
            let dx = if k <= n { depth / n as f64 } else { -depth / n as f64 };
            q += dx;
            h = b.hysteresis_force(h, q, dx);
            let f2 = b.force(q) + h;
            // Trapezoid over the step.
            let w = 0.5 * (f + f2) * dx;
            if dx > 0.0 { put += w } else { back -= w }
            f = f2;
        }
        (put, back)
    }

    /// A full squash and release loses about 2 x hysteresis of the elastic
    /// energy (less the reversal's rounding), the same at 1 kHz-like and
    /// 360 Hz-like steps; without hysteresis nothing.
    #[test]
    fn rubber_hysteresis_loop() {
        let b = BumpStop { gap: 0.02, rate: 30000.0, progression: 0.008, hysteresis: 0.15, damping: 0.0 };
        let elastic = |x: f64| {
            // Integral of force over the squash (Simpson).
            let n = 2000;
            (0..n).map(|k| 0.5 * (b.force(b.gap + x * k as f64 / n as f64) + b.force(b.gap + x * (k + 1) as f64 / n as f64)) * x / n as f64).sum::<f64>()
        };
        for depth in [0.005, 0.015, 0.03] {
            let (put, back) = rubber_loop(&b, depth, 1000);
            let (put_c, back_c) = rubber_loop(&b, depth, 280);
            let lost = put - back;
            let e = elastic(depth);
            println!("rubber {:.0} mm: in {put:.2} J, back {back:.2} J, lost {:.1} % of elastic {e:.2} J", depth * 1e3, 100.0 * lost / e);
            assert!(lost > 0.0 && lost < 2.0 * b.hysteresis * e * 1.001, "{lost} vs {e}");
            assert!(lost > 2.0 * b.hysteresis * e * 0.8, "{lost} vs {e}");
            assert!(((put_c - back_c) / lost - 1.0).abs() < 0.02, "step size: {} vs {lost}", put_c - back_c);
        }
        let elastic_only = BumpStop { hysteresis: 0.0, ..b };
        let (put, back) = rubber_loop(&elastic_only, 0.02, 1000);
        assert!((put - back).abs() < 1e-9 * put);
        assert!(BumpStop { hysteresis: 0.6, ..b }.validate().is_err());
    }

    /// No chatter: a tiny vibration on the rubber moves the force smoothly
    /// (elastic, at most 1 + 2 rubber rates), never jumps between the
    /// loading and unloading curves.
    #[test]
    fn rubber_hysteresis_is_smooth_at_a_reversal() {
        let b = BumpStop { gap: 0.02, rate: 30000.0, progression: 0.008, hysteresis: 0.15, damping: 0.0 };
        let (mut h, mut q) = (0.0, b.gap);
        for _ in 0..100 {
            q += 1e-4;
            h = b.hysteresis_force(h, q, 1e-4);
        }
        assert!((h - b.hysteresis * b.force(q)).abs() < 1e-9, "loading curve");
        let mut f = b.force(q) + h;
        for k in 0..400 {
            let dx = 2e-6 * if (k / 5) % 2 == 0 { -1.0 } else { 1.0 };
            q += dx;
            h = b.hysteresis_force(h, q, dx);
            let f2 = b.force(q) + h;
            assert!((f2 - f).abs() <= (1.0 + b.hysteresis + HYSTERESIS_RATE) * b.stiffness(q) * dx.abs() * 1.0001, "step {k}");
            f = f2;
        }
    }
}
