//! Double-wishbone suspension kinematics, linearised about the design ride
//! height.
//!
//! A double wishbone moves the wheel, at any instant, as a rotation about
//! an instant centre (IC) in the front view and another in the side view.
//! Those two points set everything this module provides:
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
//!   anti-squat from drive torque arriving through the half-shafts (a
//!   chassis-mounted differential).
//! - **Bump steer:** a constant toe change per metre of travel.
//!
//! The car uses these as generalised-force coefficients (virtual work): a
//! force F at the contact patch pushes on the suspension with F . J, where
//! J is the contact-patch motion per metre of bump; a half-shaft torque T
//! pushes with T x (upright pitch per metre). Whatever the springs do not
//! carry goes straight through the links into the body: geometric load
//! transfer, jacking and the anti effects.
//!
//! Linearised: the instant centres are fixed in the body at their design
//! positions, so roll centres do not migrate and camber gain is constant
//! over the travel. Good to a few centimetres of travel, which is all a
//! Formula Ford has.
//!
//! Sign conventions: travel is positive in bump (wheel moving up relative to
//! the body). Body frame ISO: x forward, y left, z up.

use apex_core::math::Vec3;

/// Linear kinematics of one corner.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CornerKinematics {
    /// Contact-patch motion relative to the body per metre of bump, body
    /// frame (z = 1).
    pub contact_rate: Vec3,
    /// ISO inclination change relative to the body per metre of bump [rad/m].
    pub camber_rate: f64,
    /// Steer change per metre of bump [rad/m], ISO sign (positive = left).
    pub steer_rate: f64,
    /// Upright rotation about body +y per metre of bump [rad/m].
    pub pitch_rate: f64,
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
}

impl AxleGeometry {
    /// Kinematics of the corner on side `left` of the `front` or rear axle.
    pub fn corner(&self, front: bool, left: bool) -> CornerKinematics {
        let side = if left { 1.0 } else { -1.0 };
        // Side-view IC towards the middle: behind the front wheels, ahead of
        // the rears. Rotating the upright about it to raise the contact patch
        // moves the patch away from the IC by height / length per metre.
        let toward_middle = if front { -1.0 } else { 1.0 };
        let sv = self.sv_ic_height / self.sv_swing_arm_length;
        CornerKinematics {
            contact_rate: Vec3::new(-toward_middle * sv, side * self.roll_centre_height / (0.5 * self.track), 1.0),
            camber_rate: -side / self.fv_swing_arm_length,
            steer_rate: -side * self.bump_steer,
            pitch_rate: toward_middle / self.sv_swing_arm_length,
        }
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

    /// Anti-squat fraction for a rear axle driven through half-shafts from a
    /// chassis-mounted differential (the drive force acts at the wheel
    /// centre, `wheel_radius` above the ground), carrying all the drive.
    pub fn anti_squat(&self, wheel_radius: f64, cg_height: f64, wheelbase: f64) -> f64 {
        (self.sv_ic_height - wheel_radius) / self.sv_swing_arm_length * wheelbase / cg_height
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
}
