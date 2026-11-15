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
//! fixed side-view IC (no side-view hardpoints yet), so anti-dive/-lift/-squat
//! change a little with travel, and the upright's pitch changes the caster.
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
//! bump, its rate rising with the square of its compression.
//! [`DroopLimit`]: the damper at full extension (or a droop strap) holds the
//! wheel to the body below `droop` of rebound travel: a stiff, damped stop
//! that can only pull the wheel up, never push it away. Both act along the
//! travel, like the spring.
//!
//! Sign conventions: travel is positive in bump (wheel moving up relative to
//! the body); it is the vertical motion of the contact patch, so J.z = 1.
//! Body frame ISO: x forward, y left, z up.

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
    /// Front-view linkage, solved in the left wheel's frame; None = linear.
    linkage: Option<Linkage>,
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
    /// Bump steer [rad], ISO sign.
    pub steer: f64,
    /// Upright rotation about body +y [rad] and its rate [rad/m].
    pub pitch: f64,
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
    /// Front-view hardpoints; None = linear kinematics.
    pub linkage: Option<LinkageGeometry>,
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
    /// Static ISO inclination of the left wheel [rad] (negative = top inboard).
    pub static_camber: f64,
    /// Loaded radius at static load [m].
    pub wheel_radius: f64,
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
        CornerKinematics {
            contact_rate: Vec3::new(-toward_middle * sv, side * self.roll_centre_height / (0.5 * self.track), 1.0),
            camber_rate: -side / self.fv_swing_arm_length,
            steer_rate: -side * self.bump_steer,
            pitch_rate: toward_middle / self.sv_swing_arm_length,
            side,
            sv_ic: (toward_middle * self.sv_swing_arm_length, self.sv_ic_height),
            linkage: self.linkage.map(|g| Linkage::new(&g, self.fv_ic()).expect("linkage validated when the car was loaded")),
        }
    }

    /// Checks that the linkage (if any) assembles and moves through +-80 mm.
    pub fn validate(&self) -> Result<(), String> {
        let Some(g) = &self.linkage else { return Ok(()) };
        let l = Linkage::new(g, self.fv_ic())?;
        if l.range.0 > -0.08 || l.range.1 < 0.08 {
            return Err(format!(
                "linkage only moves from {:.0} to {:+.0} mm of travel (needs +-80 mm)",
                l.range.0 * 1e3,
                l.range.1 * 1e3
            ));
        }
        Ok(())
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
        self.linkage.is_some()
    }

    /// The corner at `travel` [m].
    pub fn pose(&self, travel: f64) -> CornerPose {
        let steer = self.steer_rate * travel;
        let Some(linkage) = &self.linkage else {
            return CornerPose {
                travel,
                contact: self.contact_rate * travel,
                contact_rate: self.contact_rate,
                camber: self.camber_rate * travel,
                camber_rate: self.camber_rate,
                steer,
                pitch: self.pitch_rate * travel,
                pitch_rate: self.pitch_rate,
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
            pitch,
            pitch_rate: 1.0 / dz_dpitch,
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
        let l = self.linkage.as_ref()?;
        let st = l.solve(travel);
        let s = self.side;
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
}

/// Rate multiple at which a bump stop stops stiffening.
const BUMP_STOP_MAX_RATE: f64 = 10.0;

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

    pub fn validate(&self) -> Result<(), String> {
        if !(self.gap >= 0.0 && self.rate > 0.0 && self.progression > 0.0) {
            return Err("bump_stop: gap must be >= 0, rate and progression > 0".into());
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
        assert!(non.validate().is_ok());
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
        let b = BumpStop { gap: 0.02, rate: 50000.0, progression: 0.01 };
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
}
