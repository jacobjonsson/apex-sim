//! The car: a 6-DOF rigid body on four corners.
//!
//! # Model (first version)
//!
//! - **Body:** rigid, 6 DOF, principal inertia about the CG. Linear motion in
//!   world frame, rotation in body frame with the gyroscopic term, orientation
//!   advanced by the exponential map. Semi-implicit Euler.
//! - **Corners:** double-wishbone kinematics (see [`crate::suspension`]):
//!   each wheel moves relative to the body along one travel coordinate, with
//!   roll centres, camber gain, bump steer and anti-dive/-lift/-squat from
//!   the linkage's instant centres, which move with the travel (a solved
//!   front-view four-bar, or the whole double wishbone and tie rod in 3D).
//!   Each has its own unsprung mass on the tire's
//!   vertical spring, under the suspension spring, bump/rebound damper,
//!   anti-roll bar, progressive bump rubber (with hysteresis) and droop
//!   limit. Spring
//!   preloads are set so the car sits level at its design ride height
//!   under static load. The steering axis rides with the upright.
//! - **Wheels:** [`Wheel`] per corner (spin dynamics + transient tire).
//!   Contact forces act at the ground point under each contact patch. The
//!   inclination the tire sees is the wheel's camber relative to the ground,
//!   so it includes body roll. Tire temperatures and pressures scale the
//!   grip; `Car::new` starts the tires warm (grip factor 1), the drive tool
//!   starts them at ambient (`set_tire_temperatures`).
//! - **Steering:** through the rack where the front corners have tie rods
//!   and the car file a `rack_travel_per_rev` (APE-223): the rack moves
//!   the tie rods' inner joints, so each wheel's angle, the gear's change
//!   with lock and the Ackermann come from the hardpoints, together with
//!   the bump steer at each travel; otherwise ratio, lock and partial
//!   Ackermann (see [`crate::steering`]). Each front wheel turns
//!   about its own steering axis (caster, KPI, trail, scrub; see
//!   [`crate::steering`]), which cambers it as it steers and swings its
//!   contact point round the axis and up or down: the tire is squeezed and
//!   the car rises (APE-72). The patch's material slides over the road as
//!   the wheel turns, which the tire feels as slip velocity, and the tire
//!   force acts where the patch now is. Column torque = the two kingpin
//!   moments (tire Mz, Fx, Fy and Fz about the axis), each through its own
//!   gear ratio d(kingpin angle)/d(steering-wheel angle). Through a rack
//!   the steering can yield to that force (`[steering.stiffness]`,
//!   APE-252): the column, the rack's mounts and each tie rod give, so the
//!   road wheels lag the rim by the force along the rack.
//! - **Power:** engine, clutch, gearbox (sequential or H-pattern, reverse),
//!   compliant driveline with losses, open or limited-slip differential,
//!   driving the rear, the front or all four wheels (through a centre
//!   differential; see [`crate::drivetrain`]). A driven front wheel's
//!   half-shaft torque acts about its steering axis as well as its tire's
//!   drive force, so the column feels drive about the wheel-centre offset
//!   (the shaft's torque is reacted in the differential, not the upright,
//!   unlike the outboard brakes'). Aero drag
//!   through the CG or at a set height (pitching the car), downforce per
//!   axle along the body's -z; with an aero map all three follow the ride
//!   height (measured at the map's reference points each step), yaw and
//!   roll, and the balance moves with them (see [`crate::aero`]). A
//!   `[plank]`'s skid blocks push the floor off the ground and scrape.
//! - **Brakes:** pedal, balance bar and line pressures to each caliper's
//!   clamp, times the pads' friction at the disc's temperature, times the
//!   effective radius: a Coulomb clamp on the wheel. Each corner's disc and
//!   pads heat with the friction power and cool into the air, by radiation
//!   and into the hub (see [`crate::brakes`]); with a `[brakes.fluid]`
//!   the calipers heat from the pads and their fluid boils, the vapour
//!   lengthening the pedal and, past the master cylinder's stroke,
//!   capping the pressure; the pads wear with their temperature.
//!   `Car::new` starts them warm (in the pads' window) with new pads, the
//!   drive tool at ambient (`set_brake_temperatures`). A car file in the
//!   compact form has constant friction and no temperatures.
//! - **Ground:** any [`Surface`] (flat by default, or a track): height,
//!   normal, grip and rolling resistance under each wheel. Tire forces act in
//!   the ground plane. The tire envelops the road along its heading
//!   (tandem elliptical cams, see [`crate::envelope`]): height and slope
//!   are filtered over the contact patch, so bumps shorter than the patch
//!   are bridged and steps are climbed over ~0.15 m. Material and lateral
//!   tilt come from the point under the patch centre.
//!
//! # Unsprung mass
//!
//! The body is rigid and carries the whole car's mass and inertia; each
//! unsprung mass adds its motion relative to the body along the travel
//! (Lagrange, generalised force = F . J for a force F at the contact patch
//! moving J per metre of bump; at a steered front, J is the motion of the
//! upright's material point at the swung patch: the upright's own travel
//! twist, plus its turn about the steering axis as the bump steer changes
//! with the rack held, so J.z is no longer exactly 1). The body feels the
//! tire force at the contact patch less that relative inertia. The body's
//! acceleration seen by the unsprung masses lags one step, and their
//! rotational coupling is ignored (both small: 14-16 kg against 500 kg).
//!
//! # Fuel and mass properties (APE-189)
//!
//! The body frame's origin, [`Car::position`], is the reference point: the
//! CG of the car as its `[mass]` weighs it (with an empty tank), fixed in
//! the chassis. Every geometric point (contact patches, aero, collision
//! shapes, the drawn car) hangs off it. A car runs as weighed until it is
//! given fuel ([`Car::set_fuel`]); from then on the fuel aboard is a point
//! mass at the tank (`[fuel]`, [`crate::params::FuelParams`]): the mass,
//! the CG's offset from the reference point and the moments about the CG
//! ([`MassProperties`]) follow it, recomputed from the fuel left after
//! every step (a dozen flops, and a pure function of the state, so a
//! replay and [`Car::state_digest`] stay exact). The body's equations are
//! written about the real CG: the forces' moments about the reference
//! point less the CG lever's (`r_cg x F`, gravity left out), the CG's
//! velocity the reference point's plus `omega x r_cg`. With an empty tank
//! (or none) the lever is exactly zero and that path is skipped: a car
//! without fuel runs bit-identically to one without a tank. The springs'
//! preloads are set for the `[mass]` car, so fuel sits the car lower.
//!
//! Fuel burns in proportion to the combustion's (indicated) work, the
//! Willans line ([`crate::params::CarParams::indicated_sfc`]); the burned
//! fuel leaves the car with its velocity (no thrust). With the tank dry the
//! engine starves and dies ([`Drivetrain::set_fuel_supply`]).
//!
//! With a `[fuel.tank]` box (APE-220, [`crate::fuel`]) the fuel's centre of
//! mass sits half its level over the tank's floor, so it drops as the tank
//! empties, and its free surface sloshes under this step's specific force.
//! The sloshing moves the CG within the body at a rate `cg_rate`; the body
//! is integrated about the CG with its velocity the reference point's plus
//! `omega x r_cg + cg_rate`, and the reference point is put back from the
//! CG's new place: the CG keeps its momentum and the chassis recoils as the
//! fuel swings (the force the tank's walls put on the fuel). Burning is not
//! a recoil: the burned fuel leaves with the car's velocity, so the chassis
//! stays put and the CG jumps (by micrometres a step). The pickup can suck
//! air when the fuel piles away from it; once its collector is empty the
//! engine starves (cuts) until the fuel covers it again. `[fuel] setup_l`
//! sets the springs' preloads for that much fuel aboard.
//!
//! # Deliberate simplifications
//!
//! - Without 3D hardpoints the side view rotates about a fixed instant
//!   centre and bump steer is a constant rate.
//! - The spring is linear both ways down to the droop limit (set before it
//!   would come loose).
//! - A rear wheel's toe (bump steer, a bent link) swings its contact point
//!   about the ball joints only with a 3D linkage (APE-240); the linear
//!   kinematics and the front-view linkage have no such axis, and there the
//!   toe turns the wheel's heading but leaves its contact point.
//!
//! Frames follow docs/CONVENTIONS.md: ISO, x forward, y left, z up.

use crate::GRAVITY;
use crate::aero::{AeroAttitude, AeroCoefficients, PlankParams};
use crate::aids::{Aids, AidsInput, AidsOutput, DriverAids};
use crate::brakes::{BrakeOutput, BrakeTemperatures, PedalSensor};
use crate::drivetrain::{DriveLayout, Drivetrain, DrivetrainOutput};
use crate::envelope::TireEnvelope;
use crate::fuel::FuelInTank;
use crate::params::{CarDefinition, MassProperties};
use crate::steering::{HalfShaft, KingpinAxis, KingpinGeometry, Rack, ShaftLever};
use crate::suspension::{BumpStop, Compliance, CornerKinematics, DroopLimit};
use crate::wheel::{TireModel, Wheel, WheelInput, WheelOutput};
use apex_core::math::{Mat3, Quat, Transform, Vec3};
use apex_core::surface::{FlatGround, Surface, SurfaceContact};
use apex_core::telemetry::Channel;
use apex_tire::{Ambient, ThermalState};
use std::sync::Arc;

const AIR_DENSITY: f64 = 1.225; // kg/m^3, sea level

pub const FL: usize = 0;
pub const FR: usize = 1;
pub const RL: usize = 2;
pub const RR: usize = 3;

/// Driver inputs.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Controls {
    /// Steering-wheel angle [rad], positive = turning left (ISO).
    pub steering_wheel_angle: f64,
    /// 0..=1
    pub throttle: f64,
    /// 0..=1
    pub brake: f64,
    /// Clutch pedal 0..=1 (1 = disengaged), or None for the automatic clutch.
    pub clutch: Option<f64>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CornerOutput {
    pub wheel: WheelOutput,
    /// Vertical load [N].
    pub fz: f64,
    /// Road-wheel steer angle [rad].
    pub steer_angle: f64,
    /// Suspension travel from design ride height [m], positive in bump.
    pub travel: f64,
    /// Force in the suspension (spring, damper, anti-roll bar) along the
    /// travel [N]. What the links do not carry of `fz`. Includes
    /// `stop_force`.
    pub suspension_force: f64,
    /// Part of `suspension_force` from the bump stop (> 0, rubber
    /// compressed) or the droop limit (< 0, damper topped out) [N].
    pub stop_force: f64,
    /// ISO inclination relative to the ground [rad] (includes body roll).
    pub camber: f64,
    /// Moment about the steering axis [N m], front corners only: the tire's
    /// forces and, on a driven front, the half-shaft's torque.
    pub kingpin_moment: f64,
    /// Steering gear seen from this wheel: d(rotation about its steering
    /// axis)/d(steering-wheel angle). Fronts only.
    pub kingpin_gear: f64,
    /// How far the steering had yielded at this wheel along the rack [m]
    /// (APE-252; + = the rack's left) as the step turned the wheel
    /// (`steer_angle` includes it). Fronts only; 0 with a rigid steering.
    pub rack_yield: f64,
    /// Contact point on the ground under the patch centre, world frame [m]
    /// (where the tire force acts; for track limits).
    pub contact: Vec3,
    /// Ground normal under the patch in the body frame (its attitude as
    /// the step began): the direction of `fz` (the enveloped road's with
    /// enveloping tires).
    pub normal: Vec3,
    /// The surface's own normal there, body frame: a steered wheel's
    /// contact point is its lowest point towards it (APE-227).
    pub surface_normal: Vec3,
    /// The brake: its torque, heat and temperatures.
    pub brake: BrakeOutput,
    /// A driven front's half-shaft through its CV joints (APE-218): the
    /// joint angles, length and the moment about the kingpin per N m of
    /// drive; None without `[front.cv_joints]` or undriven.
    pub half_shaft: Option<ShaftLever>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CarOutput {
    pub corners: [CornerOutput; 4],
    /// Torque the front tires put into the steering wheel [N m], positive =
    /// turning it left. This is what force feedback renders.
    pub steering_torque: f64,
    /// The rack's torque at the steering wheel [N m]: the virtual work of
    /// both kingpin moments through their gears. Without power steering it
    /// is `steering_torque`.
    pub rack_torque: f64,
    /// The power steering's assist at the steering wheel [N m] (APE-265):
    /// `rack_torque - steering_torque`, the same sign as the rack's; 0
    /// without `[steering.assist]`.
    pub assist_torque: f64,
    /// The outside moments' share of `rack_torque` [N m] (a contact's
    /// kick, [`Car::set_kingpin_kick`]; APE-277), after the cap.
    pub kick_torque: f64,
    /// Acceleration felt by the driver (specific force), body frame [m/s^2].
    pub acceleration: Vec3,
    pub drivetrain: DrivetrainOutput,
    pub aero: AeroOutput,
    /// Fuel in the tank after the step [kg]; 0 for a car not given any
    /// ([`Car::set_fuel`]).
    pub fuel: f64,
    /// Fuel the engine burned over the step [kg/s].
    pub fuel_flow: f64,
    /// The fuel in its tank (APE-220).
    pub fuel_tank: FuelTankOutput,
    /// The driver aids, ABS, traction control and ESC (APE-264); all 0 for
    /// a car without them.
    pub aids: AidsOutput,
}

/// The fuel in its tank after the step (APE-220; all 0 without a
/// `[fuel.tank]` box or fuel aboard).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FuelTankOutput {
    /// The fuel's centre of mass moved by its sloshing: forward and left
    /// of where it rests [m].
    pub slosh: [f64; 2],
    /// Its centre of mass over the tank's floor [m].
    pub height: f64,
    /// Fuel over the pickup [m].
    pub pickup_depth: f64,
    /// Fuel in the collector [l].
    pub collector: f64,
    /// The pickup sucks air with the collector empty: the engine cuts.
    pub starved: bool,
    /// Fuel carried and none left: the engine is dead until refuelled
    /// (true with or without a tank box).
    pub dry: bool,
}

/// The air on the car over the step.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AeroOutput {
    /// What the aero map was looked up with (all 0 for a car without a
    /// map: nothing is measured).
    pub attitude: AeroAttitude,
    /// Downforce areas and drag area in use [m^2].
    pub coefficients: AeroCoefficients,
    /// Downforce on the front and rear axle [N] and the drag [N].
    pub downforce: [f64; 2],
    pub drag: f64,
    /// The ride heights measured the old way (APE-187), against the line
    /// through the front and rear contact patches instead of the ground
    /// under each reference point [m]: the two part by the road's
    /// curvature between the axles (a crest: the ground under the floor
    /// is higher). 0 for a car without a map.
    pub axle_line_height: [f64; 2],
    /// The plank (APE-211): the ground's push on the skid blocks, along
    /// the ground normal [N], and the sliding friction on them [N]; 0 with
    /// the floor clear of the ground (or no `[plank]`).
    pub plank_force: f64,
    pub plank_friction: f64,
    /// How many skids touch the ground.
    pub plank_skids: u8,
    /// The skids' friction power: friction times sliding speed, summed
    /// [W] (APE-236). What scrapes (sound) and throws sparks (graphics).
    pub plank_power: f64,
    /// Where the skids touch: the ground under them, weighted by their
    /// friction power (world [m]), and how fast they slide over it there
    /// (world [m/s]). Zero with none touching.
    pub plank_point: Vec3,
    pub plank_slide: Vec3,
    /// The deepest any skid has worn [m] (APE-236; 0 without wear).
    pub plank_wear: f64,
}

impl AeroOutput {
    /// Number of telemetry channels ([`Self::telemetry_channels`]).
    pub const TELEMETRY_WIDTH: usize = 13;

    /// The aero channels of a telemetry log or stream (APE-212), in the
    /// order of [`Self::telemetry_row`]: ride height front and rear [mm]
    /// (0 for a car without a map: nothing is measured), |yaw| and |roll|
    /// [deg], the downforce areas front and rear and the drag area in use
    /// [m^2], the balance (front share of the downforce) [%], downforce
    /// front and rear [N] and drag [N], then the plank's ground force and
    /// friction [N] (APE-211).
    pub fn telemetry_channels() -> Vec<Channel> {
        vec![
            Channel::new("ride_height_front", "mm"),
            Channel::new("ride_height_rear", "mm"),
            Channel::new("aero_yaw", "deg"),
            Channel::new("aero_roll", "deg"),
            Channel::new("cla_front", "m^2"),
            Channel::new("cla_rear", "m^2"),
            Channel::new("cda", "m^2"),
            Channel::new("aero_balance", "%"),
            Channel::new("downforce_front", "N"),
            Channel::new("downforce_rear", "N"),
            Channel::new("drag", "N"),
            Channel::new("plank_force", "N"),
            Channel::new("plank_friction", "N"),
        ]
    }

    /// This step's values of [`Self::telemetry_channels`].
    pub fn telemetry_row(&self) -> [f64; Self::TELEMETRY_WIDTH] {
        let (a, c) = (&self.attitude, &self.coefficients);
        [
            a.ride_height[0] * 1e3,
            a.ride_height[1] * 1e3,
            a.yaw.to_degrees(),
            a.roll.to_degrees(),
            c.front,
            c.rear,
            c.drag,
            c.front_share() * 100.0,
            self.downforce[0],
            self.downforce[1],
            self.drag,
            self.plank_force,
            self.plank_friction,
        ]
    }
}

#[derive(Debug, Clone, Copy)]
struct Corner {
    /// Contact patch in body coordinates at design ride height.
    anchor: Vec3,
    left: bool,
    kinematics: CornerKinematics,
    bump_stop: Option<BumpStop>,
    droop_limit: Option<DroopLimit>,
    /// Static vertical load on the tire [N].
    static_load: f64,
    /// Spring force at zero travel [N]: static load less unsprung weight.
    preload: f64,
    wheel_rate: f64,
    tire_rate: f64,
    unsprung_mass: f64,
    bump: f64,
    rebound: f64,
    anti_roll: f64,
    /// Static ISO inclination relative to the body [rad].
    camber: f64,
    /// Loaded radius at static load [m].
    radius: f64,
    /// Steering geometry at ride height (front corners).
    kingpin: Option<KingpinGeometry>,
    /// The steering axis at the travel of the last step.
    axis: Option<KingpinAxis>,
    /// A driven front's half-shaft through CV joints, its inner joint
    /// relative to `anchor` (APE-218).
    shaft: Option<HalfShaft>,
    /// Suspension travel [m] (positive = bump) and its rate [m/s].
    travel: f64,
    travel_rate: f64,
    /// The bump rubber's hysteresis force [N] (0 without hysteresis).
    rubber: f64,
    /// Compliance steer and camber (APE-237); None = rigid.
    compliance: Option<Compliance>,
    /// How far the compliance has yielded [rad]: steer and ISO
    /// inclination, relaxing towards what the tire's forces ask for
    /// ([`COMPLIANCE_LAG`]).
    yielded: (f64, f64),
    /// How far the steering has yielded at this front wheel, along the
    /// rack [m]: the column's twist and the rack's shift in its mounts
    /// (shared by both wheels) and this tie rod's stretch, relaxing
    /// towards what the kingpin moments ask for ([`COMPLIANCE_LAG`];
    /// APE-252). 0 with a rigid steering.
    rack_yield: f64,
}

/// Time constant [s] with which the compliance follows the tire's forces:
/// the bushes' and links' own damping. It also keeps the loop stable: at a
/// standstill the tire holds the contact patch on stiff, sticky bristles,
/// so a toe change within one step meets a large force against its rate,
/// and yielding to the last step's force at once overshoots back and forth
/// every step (a 1.4 kN limit cycle at 10 kHz). Backward Euler, stable at
/// any step [est: a ~30 Hz toe mode on rubber-damped mounts].
const COMPLIANCE_LAG: f64 = 0.005;

#[derive(Debug, Clone)]
pub struct Car {
    def: CarDefinition,
    corners: [Corner; 4],
    wheels: [Wheel; 4],
    drivetrain: Drivetrain,
    /// Mass, CG offset and inertia with the fuel aboard.
    mass: MassProperties,
    /// Fuel aboard [kg]; None: the car as `[mass]` weighs it, burning
    /// nothing.
    fuel: Option<f64>,
    /// Fuel per joule of indicated work [kg/J] (0 without a tank).
    isfc: f64,
    /// The fuel's surface and feed with a `[fuel.tank]` box (APE-220).
    tank: Option<FuelInTank>,
    /// How fast the sloshing moves the CG in the body frame [m/s].
    cg_rate: Vec3,
    /// Each corner's brake temperatures; None for a compact `[brakes]`
    /// (constant friction).
    brakes: Option<[BrakeTemperatures; 4]>,
    /// Friction material left on each corner's pads [m]; None without
    /// pad wear in the car file (APE-222).
    pads: Option<[f64; 4]>,
    /// Depth each plank skid has worn [m] (APE-236), one per skid of
    /// `[plank]` (empty without one): the skid stands that much higher.
    plank_wear: Vec<f64>,
    /// What the driver's brake pedal measures (APE-238): `Controls::brake`
    /// as force (the default) or as travel.
    pedal_sensor: PedalSensor,
    /// Reference point (the `[mass]` car's CG, fixed in the chassis; the
    /// CG itself with no fuel aboard), world [m].
    pub position: Vec3,
    /// Body-to-world rotation.
    pub orientation: Quat,
    /// Velocity of the reference point, world [m/s].
    pub velocity: Vec3,
    /// Angular velocity, body frame [rad/s].
    pub angular_velocity: Vec3,
    /// Road-wheel steer angles at the previous step, for steering rate.
    /// None right after creation, so a wheel that is already turned does
    /// not read as an instant steering jump (it used to kick the wheel).
    prev_steer: Option<[f64; 4]>,
    /// CG acceleration at the previous step, world, gravity included [m/s^2].
    prev_accel: Vec3,
    surface: Arc<dyn Surface>,
    /// Each tire's enveloping cams, at its static load.
    envelopes: [TireEnvelope; 4],
    /// Tires envelop the road (default); false for point contact.
    enveloping: bool,
    /// Force and moment about the CG from outside (another car, a barrier:
    /// `crate::contact`) for the next step only, world [N, N m].
    external: (Vec3, Vec3),
    /// Bent suspension and steering from big hits (APE-31; only when
    /// damage is on).
    damage: Damage,
    /// The share of its drag the air leaves it for the next step only (a
    /// car ahead's wake, APE-33); 1 in clean air.
    drag_share: f64,
    /// The rack the front wheels are steered through (APE-223); None:
    /// `[steering] ratio` and `ackermann` steer them.
    rack: Option<Rack>,
    /// The steering's compliance along the rack [m/N] (APE-252): the part
    /// both wheels share (column and rack mounts) and each tie rod's.
    /// None: rigid (also without a rack).
    steer_compliance: Option<(f64, f64)>,
    /// The column's part of `steer_compliance`'s shared one [m/N]: with
    /// power steering it twists under the driver's torque only.
    column_compliance: f64,
    /// The power steering's assist at the rim after the last step [N m]
    /// (APE-265); None before the first.
    assist: Option<f64>,
    /// ABS, traction control and ESC (APE-264); None for a car file
    /// without their tables.
    aids: Option<Aids>,
    /// Each wheel's rolling radius at its static load [m]: what the aids'
    /// wheel-speed sensors are calibrated with.
    sensor_radius: [f64; 4],
    /// Outside moments about the front kingpins for the next step [N m]
    /// and the most torque they may put on the rim [N m] (APE-277):
    /// [`Car::set_kingpin_kick`].
    kingpin_kick: Option<([f64; 2], f64)>,
    /// The steering-wheel angle the last step was driven with [rad]
    /// (APE-279).
    steering_wheel_angle: f64,
}

/// Mechanical damage: each wheel's toe bent from where it was set [rad],
/// ISO (positive turns the wheel's front to the left).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Damage {
    pub enabled: bool,
    pub toe: [f64; 4],
}

impl Damage {
    /// A wheel's toe bends at most this far [rad] (4.6 deg).
    pub const MAX_TOE: f64 = 0.08;

    /// Whether anything is bent.
    pub fn any(&self) -> bool {
        self.toe.iter().any(|t| *t != 0.0)
    }
}

impl Car {
    /// A car at rest on flat ground at the origin, facing +x.
    pub fn new(def: CarDefinition) -> Self {
        let p = &def.params;
        let m = &p.mass;
        let a = p.geometry.wheelbase * (1.0 - m.weight_front); // CG to front axle
        let b = p.geometry.wheelbase * m.weight_front; // CG to rear axle

        let corner = |front: bool, left: bool| {
            let axle = if front { &p.front } else { &p.rear };
            let tire = if front { &def.front_tire } else { &def.rear_tire };
            let track = if front { p.geometry.track_front } else { p.geometry.track_rear };
            let x = if front { a } else { -b };
            let y = if left { 0.5 * track } else { -0.5 * track };
            let static_load = def.static_load(front);
            let camber = axle.static_camber_deg.to_radians() * if left { 1.0 } else { -1.0 };
            let radius = tire.loaded_radius(static_load);
            let kingpin = front.then(|| p.steering.kingpin());
            // Driven fronts through CV joints: the inner joint from the
            // axle line and the centreline to the design contact patch.
            let shaft = axle.cv_joints.filter(|_| front && p.layout().drives(0)).map(|cv| {
                let [jx, jy, jz] = cv.inner[usize::from(!left)];
                HalfShaft { inner: Vec3::new(jx, jy - y, jz), outer_inboard: cv.outer_inboard }
            });
            Corner {
                anchor: Vec3::new(x, y, -m.cg_height),
                left,
                kinematics: def.axle_geometry(front).corner(front, left),
                bump_stop: axle.bump_stop,
                droop_limit: axle.droop_limit.map(|droop| DroopLimit { droop }),
                static_load,
                // With a set-up fuel load (APE-220) the springs carry it.
                preload: def.setup_loads()[usize::from(!front) * 2 + usize::from(!left)] - axle.unsprung_mass * GRAVITY,
                wheel_rate: axle.wheel_rate,
                tire_rate: tire.structure.vertical_stiffness,
                unsprung_mass: axle.unsprung_mass,
                bump: axle.bump_damping,
                rebound: axle.rebound_damping,
                anti_roll: axle.anti_roll_rate,
                camber,
                radius,
                kingpin,
                axis: kingpin.map(|g| KingpinAxis::new(&g, left, camber, radius)),
                shaft,
                travel: 0.0,
                travel_rate: 0.0,
                rubber: 0.0,
                compliance: axle.compliance.filter(|c| !c.is_zero()),
                yielded: (0.0, 0.0),
                rack_yield: 0.0,
            }
        };
        let corners = [corner(true, true), corner(true, false), corner(false, true), corner(false, false)];
        let fw = || Wheel::new(def.front_tire.clone(), def.front_wheel.clone());
        let rw = || Wheel::new(def.rear_tire.clone(), def.rear_wheel.clone());
        let wheels = [fw(), fw(), rw(), rw()];
        let envelopes = std::array::from_fn(|i| {
            let tire = if i < 2 { &def.front_tire } else { &def.rear_tire };
            TireEnvelope::for_tire(tire, corners[i].static_load)
        });
        let drivetrain = Drivetrain::new(p.drivetrain());

        Self {
            corners,
            wheels,
            drivetrain,
            mass: p.mass_properties(0.0),
            fuel: None,
            isfc: p.indicated_sfc().unwrap_or(0.0),
            tank: None,
            cg_rate: Vec3::ZERO,
            brakes: p.brakes.has_hardware().then(|| Self::warm_brake_states(&def)),
            pads: Self::new_pads(&def),
            plank_wear: vec![0.0; def.params.plank.as_ref().map_or(0, |pl| pl.skids.len())],
            pedal_sensor: PedalSensor::Force,
            position: Vec3::new(0.0, 0.0, m.cg_height),
            orientation: Quat::IDENTITY,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            prev_steer: None,
            prev_accel: Vec3::ZERO,
            surface: Arc::new(FlatGround),
            envelopes,
            enveloping: true,
            external: (Vec3::ZERO, Vec3::ZERO),
            damage: Damage::default(),
            drag_share: 1.0,
            rack: def.rack(),
            steer_compliance: def.rack().zip(p.steering.stiffness.filter(|k| !k.is_rigid())).map(|(r, k)| k.compliance(r.per_rad)),
            column_compliance: def.rack().zip(p.steering.stiffness).map_or(0.0, |(r, k)| k.column_compliance(r.per_rad)),
            assist: None,
            aids: Aids::new(p.brakes.abs, p.traction_control, p.stability_control),
            sensor_radius: std::array::from_fn(|i| if i < RL { def.front_tire.effective_rolling_radius(def.static_load(true)) } else { def.rear_tire.effective_rolling_radius(def.static_load(false)) }),
            kingpin_kick: None,
            steering_wheel_angle: 0.0,
            def,
        }
    }

    /// Drive on `surface` from now on (flat ground by default).
    pub fn set_surface(&mut self, surface: Arc<dyn Surface>) {
        self.surface = surface;
    }

    /// Tires envelop the road over their contact patch (true, the default)
    /// or touch it at one point (false: the model before enveloping, kept
    /// for comparisons). Planes give the same results either way.
    pub fn set_tire_enveloping(&mut self, on: bool) {
        self.enveloping = on;
    }

    /// Air and road temperature for every tire; the engine loses its heat
    /// to the air.
    pub fn set_ambient(&mut self, ambient: Ambient) {
        for w in &mut self.wheels {
            w.set_ambient(ambient);
        }
        self.drivetrain.set_ambient_temperature(ambient.air);
    }

    /// Every node of every tire at `temperature` [K]: a car that has stood
    /// in the paddock, before an out-lap (pressures as set cold).
    pub fn set_tire_temperatures(&mut self, temperature: f64) {
        for w in &mut self.wheels {
            w.set_thermal(ThermalState::uniform(temperature));
        }
    }

    /// Tires warm, at their optimum (`Thermal::warm`): how `Car::new` starts.
    pub fn warm_tires(&mut self) {
        for w in &mut self.wheels {
            let warm = w.tire().thermal.warm();
            w.set_thermal(warm);
        }
    }

    /// Every brake warm, in its pads' window: how `Car::new` starts.
    fn warm_brake_states(def: &CarDefinition) -> [BrakeTemperatures; 4] {
        let b = &def.params.brakes;
        std::array::from_fn(|i| if i < RL { &b.front } else { &b.rear }.as_ref().map_or(BrakeTemperatures::uniform(0.0), |a| a.warm()))
    }

    /// New pads all round; None without pad wear in the car file.
    fn new_pads(def: &CarDefinition) -> Option<[f64; 4]> {
        let b = &def.params.brakes;
        let (front, rear) = (b.front.as_ref()?.pad.thickness()?, b.rear.as_ref()?.pad.thickness()?);
        Some([front, front, rear, rear])
    }

    /// Friction material left on each corner's pads [FL, FR, RL, RR] [m];
    /// None without pad wear in the car file (APE-222).
    pub fn pad_thickness(&self) -> Option<[f64; 4]> {
        self.pads
    }

    /// Restore what [`Self::pad_thickness`] gave (e.g. across a reset to
    /// the grid). None, or a car without pad wear, changes nothing.
    pub fn set_pad_thickness(&mut self, pads: Option<[f64; 4]>) {
        if let (Some(p), Some(s)) = (&mut self.pads, pads) {
            *p = s;
        }
    }

    /// Depth each plank skid has worn [m], in `[plank]`'s order (APE-236);
    /// empty without a plank, zeros for a plank that does not wear.
    pub fn plank_wear(&self) -> &[f64] {
        &self.plank_wear
    }

    /// Restore what [`Self::plank_wear`] gave (e.g. across a reset to the
    /// grid: the skids keep their wear); a list of another length (another
    /// car's) changes nothing.
    pub fn set_plank_wear(&mut self, wear: &[f64]) {
        if wear.len() == self.plank_wear.len() {
            self.plank_wear.copy_from_slice(wear);
        }
    }

    /// Volume the skids have lost [m^3] (wear times face area, summed); 0
    /// without wear. Grows only: the graphics throw sparks by it.
    pub fn plank_lost(&self) -> f64 {
        let area = self.def.params.plank.as_ref().and_then(|pl| pl.skid_area_mm2).unwrap_or(0.0) * 1e-6;
        self.plank_wear.iter().sum::<f64>() * area
    }

    /// What the brake pedal measures (APE-238; `crate::brakes`, the
    /// pedal's sensor): force by default, as the robots drive.
    pub fn set_brake_pedal(&mut self, sensor: PedalSensor) {
        self.pedal_sensor = sensor;
    }

    pub fn brake_pedal(&self) -> PedalSensor {
        self.pedal_sensor
    }

    /// Every disc, pad and caliper at `temperature` [K], the fluid
    /// condensed: brakes that have stood in the paddock. The pads keep
    /// their wear. No effect on a car with constant-friction brakes.
    pub fn set_brake_temperatures(&mut self, temperature: f64) {
        if let Some(b) = &mut self.brakes {
            *b = [BrakeTemperatures::uniform(temperature); 4];
        }
    }

    /// Brakes warm, in the middle of their pads' window (as after an
    /// out-lap): how `Car::new` starts.
    pub fn warm_brakes(&mut self) {
        if self.brakes.is_some() {
            self.brakes = Some(Self::warm_brake_states(&self.def));
        }
    }

    /// Every brake's temperatures [FL, FR, RL, RR]; None for
    /// constant-friction brakes (a compact `[brakes]`).
    pub fn brake_temperatures(&self) -> Option<[BrakeTemperatures; 4]> {
        self.brakes
    }

    /// Restore temperatures taken with [`Self::brake_temperatures`] (e.g.
    /// across a reset to the grid). None, or a car without brake
    /// temperatures, changes nothing.
    pub fn set_brake_states(&mut self, states: Option<[BrakeTemperatures; 4]>) {
        if let (Some(b), Some(s)) = (&mut self.brakes, states) {
            *b = s;
        }
    }

    /// A 64-bit digest of the car's whole simulated state: body pose and
    /// velocities, every corner, wheel and tire (slip, temperatures), the
    /// drivetrain, the fuel aboard, the brakes' temperatures, and the
    /// step-to-step memory (previous steer and acceleration). The
    /// definition and the surface are left out (they do not evolve). Equal
    /// digests mean bit-identical states with
    /// overwhelming probability (`apex_core::digest`): what a replay checks
    /// at its end.
    pub fn state_digest(&self) -> u64 {
        let digest = apex_core::digest::debug_digest(&(
            &self.corners,
            &self.wheels,
            &self.drivetrain,
            (self.fuel, self.mass, self.brakes, self.pads, self.pedal_sensor, self.tank, self.cg_rate, &self.plank_wear),
            self.position,
            self.orientation,
            self.velocity,
            self.angular_velocity,
            self.prev_steer,
            self.prev_accel,
            self.enveloping,
            self.damage,
        ));
        // The aids (APE-264) only where fitted: a car without them keeps
        // the digest it had.
        match &self.aids {
            Some(a) => apex_core::digest::debug_digest(&(digest, a)),
            None => digest,
        }
    }

    /// Switch the driver aids on or off (all on as [`Self::new`] starts);
    /// an aid the car does not have stays off.
    pub fn set_aids(&mut self, on: DriverAids) {
        if let Some(a) = &mut self.aids {
            a.set_on(on);
        }
    }

    /// The aids the car has, and which of those are on; None without any.
    pub fn aids(&self) -> Option<(DriverAids, DriverAids)> {
        self.aids.as_ref().map(|a| (a.fitted(), a.on()))
    }

    /// Put `fuel` kg in the tank (up to its capacity) and burn it from now
    /// on; None: no fuel modelled, the car as `[mass]` weighs it, never
    /// running dry (how [`Self::new`] starts). An error for a car file
    /// without a `[fuel]` tank, or a negative load.
    pub fn set_fuel(&mut self, fuel: Option<f64>) -> Result<(), String> {
        let p = &self.def.params;
        self.fuel = match (fuel, &p.fuel) {
            (None, _) => None,
            (Some(_), None) => return Err("the car file has no [fuel] tank".into()),
            (Some(kg), Some(tank)) if kg >= 0.0 => Some(kg.min(tank.capacity())),
            (Some(kg), _) => return Err(format!("fuel load {kg} kg: expected 0 or more")),
        };
        self.mass = p.mass_properties(self.fuel.unwrap_or(0.0));
        self.tank = self.fuel.and(p.fuel.as_ref().and_then(|f| f.tank.as_ref())).map(FuelInTank::new);
        self.cg_rate = Vec3::ZERO;
        self.drivetrain.set_fuel_supply(self.fuel.is_none_or(|f| f > 0.0));
        Ok(())
    }

    /// Pour fuel in for `dt` at the tank's refuelling rate (`[fuel]
    /// refuel_l_per_s`) up to `target` kg (and the tank's capacity), the
    /// fuel already aboard keeping its motion (APE-220): a pit stop. True
    /// once the target is reached. An error without fuel modelled (see
    /// [`Self::set_fuel`]).
    pub fn refuel(&mut self, target: f64, dt: f64) -> Result<bool, String> {
        let (Some(fuel), Some(tank)) = (self.fuel, self.def.params.fuel) else {
            return Err("the car carries no fuel to add to".into());
        };
        let target = target.min(tank.capacity());
        let now = (fuel + tank.refuel_l_per_s * tank.density_kg_per_l * dt).min(target).max(fuel);
        self.fuel = Some(now);
        if now > 0.0 {
            self.drivetrain.set_fuel_supply(true);
            if let Some(t) = &mut self.tank {
                t.starved = false;
            }
        }
        Ok(now >= target)
    }

    /// Fuel aboard [kg]; None when the car is not given any (see
    /// [`Self::set_fuel`]).
    pub fn fuel(&self) -> Option<f64> {
        self.fuel
    }

    /// Mass, CG and inertia now (with the fuel aboard).
    pub fn mass_properties(&self) -> &MassProperties {
        &self.mass
    }

    /// The share of its drag it meets over its next step only (another
    /// car's wake: under 1), clamped to 0.3 .. 1.
    pub fn set_drag_share(&mut self, share: f64) {
        self.drag_share = share.clamp(0.3, 1.0);
    }

    /// Damage on or off (off by default: hits bend nothing).
    pub fn set_damage(&mut self, on: bool) {
        self.damage.enabled = on;
    }

    pub fn damage(&self) -> &Damage {
        &self.damage
    }

    /// Bend wheel `corner`'s toe by `by` [rad] (only with damage on; up to
    /// [`Damage::MAX_TOE`]).
    pub fn bend(&mut self, corner: usize, by: f64) {
        if self.damage.enabled {
            let t = &mut self.damage.toe[corner];
            *t = (*t + by).clamp(-Damage::MAX_TOE, Damage::MAX_TOE);
        }
    }

    /// Every tire's temperatures [FL, FR, RL, RR].
    pub fn tire_temperatures(&self) -> [ThermalState; 4] {
        std::array::from_fn(|i| *self.wheels[i].thermal())
    }

    /// Restore temperatures taken with [`Self::tire_temperatures`] (e.g.
    /// across a reset to the grid).
    pub fn set_tire_states(&mut self, states: [ThermalState; 4]) {
        for (w, s) in self.wheels.iter_mut().zip(states) {
            w.set_thermal(s);
        }
    }

    /// Whether tire temperature and pressure change the grip (default on).
    pub fn set_thermal_grip(&mut self, on: bool) {
        for w in &mut self.wheels {
            w.set_thermal_grip(on);
        }
    }

    /// Run every tire on `model` (default the Magic Formula). The brush
    /// needs a `[brush]` section in each tire file; on an error no wheel
    /// changes.
    pub fn set_tire_model(&mut self, model: TireModel) -> Result<(), String> {
        if model == TireModel::Brush && self.wheels.iter().any(|w| w.tire().brush.is_none()) {
            return Err("a tire file of this car has no [brush] section".into());
        }
        for w in &mut self.wheels {
            w.set_tire_model(model)?;
        }
        Ok(())
    }

    pub fn tire_model(&self) -> TireModel {
        self.wheels[0].tire_model()
    }

    pub fn tire_enveloping(&self) -> bool {
        self.enveloping
    }

    pub fn surface(&self) -> &Arc<dyn Surface> {
        &self.surface
    }

    /// Put the car at rest at horizontal position (x, y) facing `yaw`,
    /// sitting on the surface at its design ride height (the suspension
    /// settles any slope within a second). Engine back to idle in first
    /// (auto-start setting, engine temperature and the air it cools in kept). The tires keep their temperatures, ambient, thermal-grip setting and force model; the brakes their temperatures; the fuel stays aboard.
    pub fn place(&mut self, x: f64, y: f64, yaw: f64) {
        let fresh = Self::new(self.def.clone());
        for (old, mut new) in self.wheels.iter_mut().zip(fresh.wheels) {
            new.set_thermal(*old.thermal());
            new.set_ambient(*old.ambient());
            new.set_thermal_grip(old.thermal_grip_enabled());
            new.set_tire_model(old.tire_model()).expect("same tire as before");
            *old = new;
        }
        self.corners = fresh.corners;
        let (auto_start, oil, air) = (self.drivetrain.auto_start(), self.drivetrain.oil_temperature(), self.drivetrain.ambient_temperature());
        self.drivetrain = fresh.drivetrain;
        self.drivetrain.set_auto_start(auto_start);
        self.drivetrain.set_oil_temperature(oil);
        self.drivetrain.set_ambient_temperature(air);
        self.drivetrain.set_fuel_supply(self.fuel.is_none_or(|f| f > 0.0));
        // The fuel settles, the collector refilled.
        if let Some(t) = &mut self.tank {
            *t = FuelInTank::new(self.def.params.fuel.as_ref().and_then(|f| f.tank.as_ref()).expect("a tank box"));
        }
        self.cg_rate = Vec3::ZERO;
        self.prev_steer = None;
        self.prev_accel = Vec3::ZERO;
        if let Some(a) = &mut self.aids {
            a.reset();
        }
        self.velocity = Vec3::ZERO;
        self.angular_velocity = Vec3::ZERO;
        let heading = Quat::from_axis_angle(Vec3::Z, yaw);
        // Height of the ground under each corner (queried from well above
        // so overlapping surfaces resolve upward). The body goes on the
        // plane of their slopes, pitched and rolled with the road: set
        // down level on a slope, a car with a plank would start with a
        // skid deep in the road (APE-211).
        let probe = Vec3::new(x, y, 0.0);
        let h = self.corners.map(|c| {
            let a = probe + heading.rotate(Vec3::new(c.anchor.x, c.anchor.y, 0.0));
            self.surface.contact(a + Vec3::Z * 2.0).point.z
        });
        let a = self.corners.map(|c| c.anchor);
        let grade = 0.5 * (h[FL] + h[FR] - h[RL] - h[RR]) / (0.5 * (a[FL].x + a[FR].x - a[RL].x - a[RR].x));
        let cross = 0.5 * (h[FL] - h[FR] + h[RL] - h[RR]) / (0.5 * (a[FL].y - a[FR].y + a[RL].y - a[RR].y));
        let mean = (h[FL] + h[FR] + h[RL] + h[RR]) / 4.0;
        if grade == 0.0 && cross == 0.0 {
            // Level ground: exactly as before.
            self.orientation = heading;
            self.position = Vec3::new(x, y, mean + self.def.params.mass.cg_height);
        } else {
            self.orientation =
                heading * Quat::from_axis_angle(Vec3::Y, -grade.atan()) * Quat::from_axis_angle(Vec3::X, cross.atan());
            // The anchors' centroid onto the corners' mean height.
            let centroid = (a[FL] + a[FR] + a[RL] + a[RR]) * 0.25;
            self.position = Vec3::new(x, y, mean - self.orientation.rotate(centroid).z);
        }
    }

    pub fn definition(&self) -> &CarDefinition {
        &self.def
    }

    /// Steering axis of a front corner as the last step used it, at that
    /// step's suspension travel (None for the rears).
    pub fn kingpin(&self, corner: usize) -> Option<&KingpinAxis> {
        self.corners[corner].axis.as_ref()
    }

    /// Suspension kinematics of a corner.
    pub fn corner_kinematics(&self, corner: usize) -> &CornerKinematics {
        &self.corners[corner].kinematics
    }

    pub fn wheel(&self, corner: usize) -> &Wheel {
        &self.wheels[corner]
    }

    pub fn drivetrain(&self) -> &Drivetrain {
        &self.drivetrain
    }

    /// Whether each wheel [FL, FR, RL, RR] is driven (the car file's
    /// `driveline.layout`).
    pub fn driven_wheels(&self) -> [bool; 4] {
        self.def.params.driven_wheels()
    }

    /// Sequential shift requests (ignored while a shift is in progress or
    /// in H-pattern mode).
    pub fn shift_up(&mut self) {
        self.drivetrain.shift_up();
    }

    pub fn shift_down(&mut self) {
        self.drivetrain.shift_down();
    }

    /// H-pattern lever position (-1 reverse, 0 neutral, 1.. gears), every
    /// step while a shifter is in use; None for sequential shifting. See
    /// [`Drivetrain::set_lever`].
    pub fn set_lever(&mut self, lever: Option<i32>) {
        self.drivetrain.set_lever(lever);
    }

    /// Starter button, held (set every step). See
    /// [`Drivetrain::set_starter`].
    pub fn set_starter(&mut self, pressed: bool) {
        self.drivetrain.set_starter(pressed);
    }

    /// The engine's oil and coolant at `temperature` [K]: a cold start
    /// after standing at that ambient (warm, 90 degC, by default). Kept by
    /// [`Self::place`]. See [`Drivetrain::set_oil_temperature`].
    pub fn set_engine_temperature(&mut self, temperature: f64) {
        self.drivetrain.set_oil_temperature(temperature);
    }

    /// The engine's oil and coolant temperature [K].
    pub fn engine_temperature(&self) -> f64 {
        self.drivetrain.oil_temperature()
    }

    /// Switch the engine off (dead and still, as parked): the starter, or
    /// auto-start once the clutch is pressed or the box is in neutral,
    /// brings it back. A cold start: with [`Self::set_engine_temperature`]
    /// at the air's. See [`Drivetrain::stop_engine`].
    pub fn stop_engine(&mut self) {
        self.drivetrain.stop_engine();
    }

    /// Auto-start (default on): a stalled engine restarts on the starter by
    /// itself once the clutch is pressed or the box is in neutral. Kept by
    /// [`Self::place`]. See [`Drivetrain::set_auto_start`].
    pub fn set_auto_start(&mut self, on: bool) {
        self.drivetrain.set_auto_start(on);
    }

    /// Put the car in straight-line motion at `speed` along its heading, with
    /// free-rolling wheels.
    pub fn set_speed(&mut self, speed: f64) {
        self.velocity = self.orientation.rotate(Vec3::X) * speed;
        for (wheel, corner) in self.wheels.iter_mut().zip(&self.corners) {
            wheel.set_rolling(speed, corner.static_load);
        }
        // The carrier: the driven axle's mean wheel speed (all-wheel drive:
        // the centre differential's split of the two).
        let axle = |l: usize, r: usize| 0.5 * (self.wheels[l].omega() + self.wheels[r].omega());
        let p = &self.def.params;
        let carrier = match (p.layout(), &p.centre_diff) {
            (DriveLayout::Front, _) => axle(FL, FR),
            (DriveLayout::All, Some(c)) => c.front_share * c.front_ratio * axle(FL, FR) + (1.0 - c.front_share) * axle(RL, RR),
            _ => axle(RL, RR),
        };
        self.drivetrain.match_speed(carrier);
        if let Some(a) = &mut self.aids {
            a.reset();
        }
    }

    /// CG velocity in body coordinates [m/s].
    pub fn body_velocity(&self) -> Vec3 {
        self.orientation.inverse_rotate(self.velocity)
    }

    /// Body frame (origin at the CG) in the world: `pose().transform_point`
    /// takes a body-frame point to world coordinates.
    pub fn pose(&self) -> Transform {
        Transform::new(self.position, self.orientation)
    }

    /// Road-wheel steer angles for a steering-wheel angle: [FL, FR, RL, RR].
    pub fn steer_angles(&self, steering_wheel_angle: f64) -> [f64; 4] {
        let [l, r] = self.front_steer(steering_wheel_angle).map(|(angle, _)| angle);
        [l, r, 0.0, 0.0]
    }

    /// The rack the front wheels are steered through, if any (APE-223).
    pub fn rack(&self) -> Option<&Rack> {
        self.rack.as_ref()
    }

    /// Front road-wheel steer angles and their rates d(angle)/d(steering-wheel
    /// angle): the steering gear seen from each wheel. Past the lock the
    /// angles stop and the rates hold their at-lock values (the soft lock
    /// renders the rack's end stop). Through a rack: what the rack adds to
    /// each wheel's bump steer at its present travel.
    pub fn front_steer(&self, steering_wheel_angle: f64) -> [(f64, f64); 2] {
        if let Some(rack) = &self.rack {
            let x = rack.position(steering_wheel_angle);
            return [FL, FR].map(|i| {
                let c = &self.corners[i];
                let pose = c.kinematics.pose_with_rack(c.travel, x);
                (pose.steer - c.kinematics.pose(c.travel).steer, pose.steer_per_rack * rack.rate(steering_wheel_angle))
            });
        }
        let p = &self.def.params;
        let s = &p.steering;
        let lock = s.max_wheel_angle_deg.to_radians();
        let d = s.road_wheel(steering_wheel_angle).clamp(-lock, lock);
        // A progressive rack's pitch (APE-274), held at the lock.
        let pitch = s.pitch(steering_wheel_angle.clamp(-s.lock(), s.lock()));
        // Turn radius of the front-axle centre r = L / tan(d); the wheels
        // aim at a centre `half` nearer (inner, left for d > 0) or farther,
        // for the chosen fraction of ideal Ackermann:
        // angle = atan(L / (r -+ half)) = atan(L t / (L -+ half t)), t = tan d.
        let l = p.geometry.wheelbase;
        let t = d.tan();
        let half = 0.5 * p.geometry.track_front * s.ackermann;
        [half, -half].map(|h| {
            let den = l - h * t;
            let u = l * t / den;
            let rate = l * l / (den * den) * (1.0 + t * t) / (1.0 + u * u) / s.ratio * pitch;
            (u.atan(), rate)
        })
    }

    /// Add a force and a moment about the reference point [`Self::position`]
    /// (world frame [N, N m]) from outside the car for the next
    /// [`Self::step`] only: contact with another car or a barrier
    /// (`crate::contact`).
    pub fn apply_external(&mut self, force: Vec3, moment: Vec3) {
        self.external.0 += force;
        self.external.1 += moment;
    }

    /// The point of the floor `x` behind the front axle, `y` left of the
    /// centreline and `height` above the ground with the car at rest at its
    /// design ride height, relative to the reference point, world frame.
    fn floor_point(&self, rot: &Mat3, x: f64, y: f64, height: f64) -> Vec3 {
        let p = &self.def.params;
        let front_axle = p.geometry.wheelbase * (1.0 - p.mass.weight_front); // ahead of the CG
        rot.mul_vec(Vec3::new(front_axle - x, y, height - p.mass.cg_height))
    }

    /// The ground under a point of the car (world): queried from a little
    /// above it, as the wheels are, so that where surfaces overlap the one
    /// the car is on wins.
    fn ground_under(&self, point: Vec3) -> SurfaceContact {
        self.surface.contact(point + Vec3::Z * 0.3)
    }

    /// What the aero map sees now: the ride height at each reference point
    /// above the ground sampled under it, along that ground's normal; yaw
    /// of the air; roll relative to the ground (the patches' mean normal).
    /// Also the ride heights against the line through the front and rear
    /// axles' patch midpoints (`contact`: this step's patches, world), the
    /// measure before APE-211. See [`crate::aero`].
    fn aero_attitude(&self, contact: &[Vec3; 4], normal: &[Vec3; 4]) -> (AeroAttitude, [f64; 2]) {
        let p = &self.def.params;
        let Some(map) = &p.aero.map else { return (AeroAttitude::default(), [0.0; 2]) };
        let rot = self.orientation.to_mat3();
        let wb = p.geometry.wheelbase;
        let n = (normal[FL] + normal[FR] + normal[RL] + normal[RR]).try_normalize().unwrap_or(Vec3::Z);
        let (mid_front, mid_rear) = ((contact[FL] + contact[FR]) * 0.5, (contact[RL] + contact[RR]) * 0.5);
        let xs = map.reference_x(wb);
        let mut axle_line = [0.0; 2];
        let ride_height = std::array::from_fn(|k| {
            let point = self.position + self.floor_point(&rot, xs[k], 0.0, map.ride_height[k]);
            let line = mid_front + (mid_rear - mid_front) * (xs[k] / wb);
            axle_line[k] = (point - line).dot(n);
            let g = self.ground_under(point);
            (point - g.point).dot(g.normal)
        });
        // Yaw: none at a standstill (where it has no direction and no air).
        let v = self.body_velocity();
        let attitude = AeroAttitude {
            ride_height,
            yaw: if v.x.abs() + v.y.abs() < 0.5 { 0.0 } else { v.y.abs().atan2(v.x) },
            roll: rot.column(1).dot(n).clamp(-1.0, 1.0).asin().abs(),
        };
        (attitude, axle_line)
    }

    /// The ground's force on the plank's skid blocks (APE-211): each skid
    /// below the ground under it is pushed out along the ground normal by a
    /// spring-damper (pushing only) and slides with Coulomb friction
    /// (smoothed below ~5 cm/s, so a car resting on its plank creeps rather
    /// than chatters). A worn skid stands its wear higher (APE-236). Force
    /// and moment about the reference point, world, and each skid's load
    /// times sliding speed [N m/s] (what wears it).
    fn plank_force(&self, out: &mut AeroOutput) -> (Vec3, Vec3, [f64; PlankParams::MAX_SKIDS]) {
        const CREEP: f64 = 0.05; // m/s
        let mut work = [0.0; PlankParams::MAX_SKIDS];
        let Some(plank) = &self.def.params.plank else { return (Vec3::ZERO, Vec3::ZERO, work) };
        let rot = self.orientation.to_mat3();
        let omega = rot.mul_vec(self.angular_velocity);
        let (mut force, mut torque) = (Vec3::ZERO, Vec3::ZERO);
        let (mut centre, mut slid) = (Vec3::ZERO, Vec3::ZERO);
        for (k, &[x, y, height]) in plank.skids.iter().enumerate() {
            let r = self.floor_point(&rot, x, y, height + self.plank_wear[k]);
            let point = self.position + r;
            let g = self.ground_under(point);
            let n = g.normal;
            let depth = (g.point - point).dot(n);
            if depth <= 0.0 {
                continue;
            }
            let v = self.velocity + omega.cross(r);
            let vn = v.dot(n);
            let push = (plank.stiffness * depth - plank.damping * vn).max(0.0);
            let slide = v - n * vn;
            let friction = slide * (-plank.friction * push / (slide.length_squared() + CREEP * CREEP).sqrt());
            let f = n * push + friction;
            force += f;
            torque += (r + n * depth).cross(f); // at the ground under the skid
            out.plank_force += push;
            out.plank_friction += friction.length();
            out.plank_skids += 1;
            let speed = slide.length();
            let power = friction.length() * speed;
            out.plank_power += power;
            // Weighted by friction power, and by a share of the push so a
            // skid resting on the ground still says where it is (and a
            // little more: one lifting out of it pushes nothing).
            let weight = power + 1e-3 * push + 1e-9;
            centre += (g.point - self.position) * weight;
            slid += slide * weight;
            work[k] = push * speed;
        }
        if out.plank_skids > 0 {
            let total = out.plank_power + 1e-3 * out.plank_force + 1e-9 * f64::from(out.plank_skids);
            out.plank_point = self.position + centre * (1.0 / total);
            out.plank_slide = slid * (1.0 / total);
        }
        (force, torque, work)
    }

    /// Moments from outside the tires about the front kingpins [N m, FL
    /// and FR, ISO: positive turns the wheel left] for the next step, such
    /// as a contact's kick on a front wheel (APE-30, APE-277). They join
    /// the tires' kingpin moments, so the rack's torque, the power
    /// steering and the steering's compliance (`[steering.stiffness]`)
    /// all answer them in the same step. Their torque at the rim (through
    /// each wheel's gear) is held to `max_rim` [N m], both scaled together,
    /// so a big hit cannot spin a direct-drive wheel hard; it is
    /// `CarOutput::kick_torque`. The step uses them once.
    pub fn set_kingpin_kick(&mut self, moments: [f64; 2], max_rim: f64) {
        self.kingpin_kick = (moments != [0.0; 2]).then_some((moments, max_rim));
    }

    /// The steering-wheel angle the last step was driven with [rad]; 0
    /// before the first.
    pub fn steering_wheel_angle(&self) -> f64 {
        self.steering_wheel_angle
    }

    pub fn step(&mut self, controls: &Controls, dt: f64) -> CarOutput {
        apex_core::profile_scope!("car step");
        self.steering_wheel_angle = controls.steering_wheel_angle;
        let p = &self.def.params;
        let mass = self.mass.mass;
        let gravity = Vec3::new(0.0, 0.0, -GRAVITY);
        let rot = self.orientation.to_mat3();
        let to_body = rot.transpose();
        let omega_world = rot.mul_vec(self.angular_velocity);
        let body_up = rot.column(2);
        // Through a rack the linkage gives the whole steer (the rack's and
        // the bump steer together) and its gear at each corner's travel.
        let rack = self.rack.as_ref().map(|r| (r.position(controls.steering_wheel_angle), r.rate(controls.steering_wheel_angle)));
        let front_steer = if rack.is_some() { [(0.0, 0.0); 2] } else { self.front_steer(controls.steering_wheel_angle) };
        let driver_steer = [front_steer[0].0, front_steer[1].0, 0.0, 0.0];
        let pedal = controls.brake.clamp(0.0, 1.0);
        let axle_brakes = [p.brakes.axle(true), p.brakes.axle(false)];
        // Each axle's circuit with the vapour in its calipers (APE-222): the
        // pedal that reaches the pads, and how far the pedal travels.
        let vapour = self.brakes.map_or([0.0; 2], |b| [b[FL].vapour + b[FR].vapour, b[RL].vapour + b[RR].vapour]);
        let hydraulics = [p.brakes.hydraulics(true, pedal, vapour[0], self.pedal_sensor), p.brakes.hydraulics(false, pedal, vapour[1], self.pedal_sensor)];
        // The driver aids (APE-264): each wheel's pressure through the
        // hydraulic unit, and what traction control lets the engine give,
        // on the sensors as the step begins.
        let mut throttle = controls.throttle;
        let mut wheel_pedal = [hydraulics[0].0, hydraulics[0].0, hydraulics[1].0, hydraulics[1].0];
        let mut aids_out = AidsOutput::default();
        if let Some(aids) = &mut self.aids {
            let input = AidsInput {
                wheel_speed: std::array::from_fn(|i| self.wheels[i].omega() * self.sensor_radius[i]),
                pedal: [hydraulics[0].0, hydraulics[1].0],
                driven: p.driven_wheels(),
                // Through the rack's gear at this angle (a progressive
                // rack quickens off centre, APE-274), held at the lock.
                steer: {
                    let lock = p.steering.max_wheel_angle_deg.to_radians();
                    p.steering.road_wheel(controls.steering_wheel_angle).clamp(-lock, lock)
                },
                yaw_rate: self.angular_velocity.z,
                accel_x: to_body.mul_vec(self.prev_accel - gravity).x,
                engine_rpm: self.drivetrain.rpm(),
                idle_rpm: p.engine.idle_rpm,
                line_pressure: [p.brakes.line_pressure(true).unwrap_or(0.0), p.brakes.line_pressure(false).unwrap_or(0.0)],
                wheelbase: p.geometry.wheelbase,
            };
            (wheel_pedal, throttle, aids_out) = aids.step(&input, controls.throttle, dt);
        }

        let mut out = CarOutput { aids: aids_out, ..CarOutput::default() };
        let mut force = gravity * mass;
        let mut torque = Vec3::ZERO; // about the reference point, world frame
        let mut brakes = [0.0; 4];
        let mut corner_speed = [0.0; 4]; // over the ground, for the brakes' cooling
        let mut steer = [0.0; 4];
        let mut tire_force = [Vec3::ZERO; 4];
        let mut contact = [Vec3::ZERO; 4];
        let mut normal = [Vec3::ZERO; 4]; // ground normal under each patch, world
        let mut travel_dir = [Vec3::ZERO; 4]; // contact-patch motion per metre of bump, world
        let mut column_gear = [0.0; 2]; // d(kingpin angle)/d(steering-wheel angle), fronts
        let mut pitch_rate = [0.0; 4]; // upright pitch per metre of travel
        let mut spin_on_axis = [0.0; 2]; // half-shaft's kingpin moment per N m, fronts
        let mut half_shaft = [None; 2];

        for i in 0..4 {
            let c = self.corners[i];
            let front = i < 2;
            let (mut rack_at, rack_gear) = rack.filter(|_| front).unwrap_or((0.0, 0.0));
            // The steering has yielded to the kingpin moments (APE-252):
            // the tie rod pulls its upright from a rack that has moved.
            let rack_yield = if front && self.steer_compliance.is_some() { c.rack_yield } else { 0.0 };
            if rack_yield != 0.0 {
                rack_at += rack_yield;
            }
            let mut pose = c.kinematics.pose_with_rack(c.travel, rack_at);
            pitch_rate[i] = pose.pitch_rate;

            // Wheel orientation: steer (driver + bump steer) and camber
            // relative to the body, then the body's attitude. The spin axis
            // gives heading and inclination relative to the ground.
            steer[i] = driver_steer[i] + pose.steer + self.damage.toe[i];
            // Compliance (APE-237): the bushes and links have yielded to
            // the tire's forces so far; the upright leans with the camber
            // part as if the suspension had put it there.
            if c.compliance.is_some() {
                steer[i] += c.yielded.0;
                pose.camber += c.yielded.1;
            }
            let heading_rate = self.prev_steer.map_or(0.0, |prev| (steer[i] - prev[i]) / dt);

            // The steering axis where the suspension has carried it; turning
            // about it cambers the wheel and swings its contact point.
            let travel_camber = c.camber + pose.camber;
            let kingpin = c.kingpin.map(|g| {
                let axis = KingpinAxis::new(&g.moved(c.left, c.camber, c.radius, &pose), c.left, travel_camber, c.radius);
                let (delta, rate) = axis.solve(steer[i]);
                column_gear[i] = rate * (front_steer[i].1 + pose.steer_per_rack * rack_gear);
                let wheel = axis.steer(delta);
                // Through CV joints the shaft's angles follow the travel
                // (the inner joint stays with the body) and the steer.
                half_shaft[i] = c.shaft.map(|s| axis.shaft_lever(&wheel, c.left, &HalfShaft { inner: s.inner - pose.contact, ..s }));
                spin_on_axis[i] = half_shaft[i].map_or_else(|| axis.drive_lever(&wheel), |s| s.lever);
                (axis, wheel, rate)
            });
            self.corners[i].axis = kingpin.map(|(axis, ..)| axis);

            // The wheel turned with the upright (camber change, pitch) about
            // the design contact patch: its centre, relative to where that
            // patch's material point has moved (`pose.contact`), and the
            // disc's lowest point along the body's z, where the kingpin
            // geometry measures from (`KingpinGeometry::moved`).
            let upright = Quat::from_axis_angle(Vec3::Y, pose.pitch) * Quat::from_axis_angle(Vec3::X, -pose.camber);
            let (sg, cg) = c.camber.sin_cos();
            let hub = upright.rotate(Vec3::new(0.0, sg, cg) * c.radius);
            let (st, ct) = travel_camber.sin_cos();
            let lowest = hub - Vec3::new(0.0, st, ct) * c.radius;
            let spin = upright.rotate(Vec3::new(0.0, cg, -sg));

            // An unsteered wheel with a toe link (a 3D linkage) turns with
            // its upright about the ball joints' axis by its toe, the bump
            // steer and a bent link's (APE-240): its contact point swings
            // as a front one does about its kingpin. Not at the front, where
            // the kingpin axis already turns the wheel by the whole steer.
            let toe = pose.toe_axis.filter(|_| kingpin.is_none()).map(|a| {
                let axis = KingpinAxis::through(a.point, a.direction, hub, spin, c.radius);
                let (delta, rate) = axis.solve(steer[i]);
                (axis, axis.steer(delta), rate)
            });
            // The turned wheel (axis, wheel, d(delta)/d(heading)) and where
            // its axis is measured from, relative to the upright's material
            // point at the design patch: the kingpin from the unsteered
            // wheel's lowest point (`KingpinGeometry::moved`), the toe axis
            // from the material point itself.
            let turned = kingpin.map(|k| (k, lowest)).or(toe.map(|t| (t, Vec3::ZERO)));

            // Ask from a little above: the patch dips below the ground as
            // the tire deflects. The tire envelops the road over its patch
            // along its heading (see `crate::envelope`).
            let query = self.position + rot.mul_vec(c.anchor + pose.contact + turned.map_or(lowest, |((_, w, _), o)| o + w.contact)) + body_up * 0.3;
            let mut g = self.surface.contact(query);
            let ground = g.normal;
            if self.enveloping {
                let (ss, cs) = steer[i].sin_cos();
                let ahead = rot.mul_vec(Vec3::new(cs, ss, 0.0));
                if let Some(heading) = Vec3::new(ahead.x, ahead.y, 0.0).try_normalize() {
                    g = self.envelopes[i].contact(self.surface.as_ref(), query, &g, heading);
                }
            }
            // A steered wheel stands on its lowest point towards the ground
            // (with the body pitched or rolled, not along the body's z): the
            // surface's own normal, not the enveloped road's, whose slope
            // over a kerb ridge is the envelope's to take.
            let kingpin = kingpin.map(|(axis, wheel, rate)| (axis, wheel.on_ground(to_body.mul_vec(ground)), rate));
            let turned = turned.map(|((axis, wheel, rate), o)| ((axis, wheel.on_ground(to_body.mul_vec(ground)), rate), o));

            // Where the wheel is: the contact patch moves with the travel
            // and, at the front, swings with the steer (and goes up or down:
            // the tire squeezes and the car rises; `crate::steering`); at
            // the rear with the toe, about the ball joints (APE-240).
            // Motion relative to the body, body frame: per metre of bump the
            // upright's material point at the patch moves `j`, plus its turn
            // about the steering axis as the bump steer changes at a fixed
            // rack (exact virtual work for the tire force at the patch); the
            // rack itself turns it about the axis at the rest of the
            // heading's rate.
            //
            // The wheel stands on its lowest point, not on the material
            // point that was there at design: with the upright pitched by
            // the anti geometry they are R sin(pitch) apart (~1.5 mm at
            // 20 mm of travel, APE-227). Unsteered wheels: the lowest point
            // towards the ground; steered ones: `on_ground` above.
            let turn = pose.turn_rate();
            let (shift, j, swing) = match turned {
                Some(((axis, wheel, rate), origin)) => {
                    let patch = axis.patch_velocity(&wheel);
                    // d(delta)/d(travel) at a fixed rack: the heading must
                    // follow the bump steer, less what the upright's own
                    // turn gives it.
                    let bump_turn = rate * (pose.steer_rate - wheel.heading_rate(turn));
                    let shift = origin + wheel.contact;
                    let j = pose.contact_rate + turn.cross(shift) + patch * bump_turn;
                    let rack_turn = rate * (heading_rate - pose.steer_rate * c.travel_rate);
                    (shift, j, patch * rack_turn)
                }
                None => {
                    let n = to_body.mul_vec(ground);
                    let down = -(n - spin * spin.dot(n)).try_normalize().unwrap_or(Vec3::Z);
                    let shift = hub + down * c.radius;
                    (shift, pose.contact_rate + turn.cross(shift), Vec3::ZERO)
                }
            };
            let r = rot.mul_vec(c.anchor + pose.contact + shift);
            let point = self.position + r;
            travel_dir[i] = rot.mul_vec(j);
            let vel = self.velocity + omega_world.cross(r) + travel_dir[i] * c.travel_rate + rot.mul_vec(swing);

            let n = g.normal;
            let deflection = c.static_load / c.tire_rate - n.dot(point - g.point);
            let fz = (c.tire_rate * deflection).max(0.0); // 0: wheel off the ground

            let body_camber = turned.map_or(travel_camber, |((_, w, _), _)| w.camber);
            let (ss, cs) = steer[i].sin_cos();
            let (sc, cc) = body_camber.sin_cos();
            let axis = rot.mul_vec(Vec3::new(-ss * cc, cs * cc, -sc));
            let hx = axis.cross(n).try_normalize().unwrap_or(Vec3::X);
            let hy = n.cross(hx);
            let camber = (-axis.dot(n)).clamp(-1.0, 1.0).asin();

            // The brake's clamp at the disc's temperature and the pads' wear as
            // the step begins, at the pedal the circuit passes on.
            let disc = self.brakes.map_or(0.0, |b| b[i].disc);
            let travel = hydraulics[usize::from(!front)].1;
            let (brake_torque, friction) = axle_brakes[usize::from(!front)].torque(wheel_pedal[i], disc, self.pads.map_or(f64::INFINITY, |pads| pads[i]));
            let input = WheelInput {
                fz,
                vx: vel.dot(hx),
                vy: vel.dot(hy),
                camber,
                drive_torque: 0.0, // driven: applied below, after the drivetrain solve
                brake_torque,
                yaw_rate: omega_world.dot(n) + heading_rate,
                surface: g.properties,
            };
            brakes[i] = input.brake_torque;
            corner_speed[i] = input.vx.hypot(input.vy);
            let w = self.wheels[i].update_contact(&input, dt);

            tire_force[i] = hx * w.forces.fx + hy * w.forces.fy + n * fz;
            if let Some(k) = &c.compliance {
                let (toe, lean) = k.deflection(c.left, w.forces.fx, w.forces.fy);
                let a = dt / (COMPLIANCE_LAG + dt);
                let y = &mut self.corners[i].yielded;
                *y = (y.0 + a * (toe - y.0), y.1 + a * (lean - y.1));
            }
            contact[i] = point - n * n.dot(point - g.point);
            normal[i] = n;
            torque += n * w.forces.mz;

            out.corners[i] = CornerOutput {
                wheel: w,
                fz,
                steer_angle: steer[i],
                travel: c.travel,
                suspension_force: 0.0, // below
                stop_force: 0.0,
                camber,
                kingpin_moment: kingpin.map_or(0.0, |(axis, s, _)| axis.moment_of(&s, to_body.mul_vec(tire_force[i]), to_body.mul_vec(n), w.forces.mz)),
                kingpin_gear: column_gear.get(i).copied().unwrap_or(0.0),
                rack_yield,
                contact: contact[i],
                normal: to_body.mul_vec(n),
                surface_normal: to_body.mul_vec(ground),
                brake: BrakeOutput { capacity: brake_torque, friction, pedal_travel: travel, pad_left: self.pads.map(|pads| pads[i]), ..BrakeOutput::default() },
                half_shaft: half_shaft.get(i).copied().flatten(),
            };
        }
        self.prev_steer = Some(steer);

        // Spin: undriven wheels are free; driven ones are coupled through the
        // drivetrain.
        let driven = p.driven_wheels();
        for i in (0..4).filter(|&i| !driven[i]) {
            out.corners[i].brake.power = self.wheels[i].integrate_spin(&out.corners[i].wheel, out.corners[i].fz, 0.0, brakes[i], dt);
        }
        let loads = std::array::from_fn(|i| {
            if driven[i] { self.wheels[i].load_torque(&out.corners[i].wheel, out.corners[i].fz) } else { 0.0 }
        });
        // The driven wheels' brake and rolling resistance, the clamp they
        // integrate with: the driveline solves with it (APE-261).
        self.drivetrain.set_wheel_friction(std::array::from_fn(|i| {
            if driven[i] { brakes[i].max(0.0) + Wheel::rolling_torque(&out.corners[i].wheel, out.corners[i].fz) } else { 0.0 }
        }));
        out.drivetrain = self.drivetrain.step(
            throttle,
            controls.clutch,
            self.wheels.each_ref().map(Wheel::omega),
            loads,
            self.wheels.each_ref().map(Wheel::inertia),
            dt,
        );
        for i in (0..4).filter(|&i| driven[i]) {
            let torque = out.drivetrain.wheel_torques[i];
            out.corners[i].brake.power = self.wheels[i].integrate_spin(&out.corners[i].wheel, out.corners[i].fz, torque, brakes[i], dt);
            // A driven front: the half-shaft's torque on the hub, about the
            // steering axis (its reaction is in the differential).
            if i < RL {
                out.corners[i].kingpin_moment += torque * spin_on_axis[i];
            }
        }
        self.drivetrain.integrate_twist(self.wheels.each_ref().map(Wheel::omega), dt);
        // Brakes: heated by their friction power, cooled by the air; the
        // fluid boils past its boiling point, the pads wear.
        if let Some(states) = &mut self.brakes {
            for (i, state) in states.iter_mut().enumerate() {
                let axle = if i < RL { &p.brakes.front } else { &p.brakes.rear };
                if let Some(a) = axle {
                    let b = &mut out.corners[i].brake;
                    let pad_left = self.pads.map(|pads| pads[i]);
                    b.hub_heat = a.step(state, b.power, corner_speed[i], self.wheels[i].ambient(), pad_left, dt);
                    if let Some(fluid) = &p.brakes.fluid {
                        a.boil(state, fluid, dt);
                    }
                    if let Some(pads) = &mut self.pads {
                        pads[i] = (pads[i] - a.wear(b.power, state.pad, dt)).max(0.0);
                        b.pad_left = Some(pads[i]);
                    }
                    b.temperatures = Some(*state);
                }
            }
        }
        // Fuel: burned in proportion to the indicated work; dry, the engine
        // starves from the next step.
        if let Some(fuel) = &mut self.fuel {
            out.fuel_flow = self.isfc * out.drivetrain.indicated_power;
            *fuel = (*fuel - out.fuel_flow * dt).max(0.0);
            out.fuel = *fuel;
            out.fuel_tank.dry = *fuel == 0.0;
            if *fuel == 0.0 {
                self.drivetrain.set_fuel_supply(false);
            }
            // The pickup and its collector (APE-220): a starved engine cuts
            // from the next step, and fires again once fed.
            if let (Some(t), Some(f)) = (&mut self.tank, &p.fuel)
                && let Some(box_) = &f.tank
            {
                let litres = *fuel / f.density_kg_per_l;
                t.feed(box_, litres, out.fuel_flow / f.density_kg_per_l, dt);
                if *fuel > 0.0 {
                    self.drivetrain.set_fuel_supply(!t.starved);
                }
                out.fuel_tank.starved = t.starved;
                out.fuel_tank.collector = t.collector;
                out.fuel_tank.pickup_depth = t.pickup_depth(box_, litres);
            }
        }
        // Outside moments on the front uprights (APE-277): they join the
        // tires', their torque at the rim held to the cap.
        if let Some((m, max_rim)) = self.kingpin_kick.take() {
            let rim = m[0] * out.corners[FL].kingpin_gear + m[1] * out.corners[FR].kingpin_gear;
            let scale = if rim.abs() > max_rim { max_rim / rim.abs() } else { 1.0 };
            out.kick_torque = rim * scale;
            out.corners[FL].kingpin_moment += m[0] * scale;
            out.corners[FR].kingpin_moment += m[1] * scale;
        }
        // Rack: each kingpin moment through its own gear (virtual work).
        out.rack_torque = [FL, FR].iter().map(|&i| out.corners[i].kingpin_moment * out.corners[i].kingpin_gear).sum();
        out.steering_torque = out.rack_torque;
        // Power steering (APE-265): the motor takes its share; the driver
        // feels the rest.
        if let Some(a) = &p.steering.assist {
            let speed = self.body_velocity().x;
            out.assist_torque = a.step(&mut self.assist, out.rack_torque, speed, dt);
            out.steering_torque -= out.assist_torque;
        }
        // The steering yields to it (APE-252): each wheel's force along the
        // rack is its kingpin moment's virtual work per metre of rack. The
        // column and rack mounts give to both together, each tie rod to its
        // own; the yield follows with the compliance's lag, which keeps it
        // stable at rest against the tire's sticky bristles as it does
        // there. Massless: the column still feels the moments' work.
        if let (Some((mut shared, rod)), Some(r)) = (self.steer_compliance, &self.rack) {
            // The rack's travel per radian of rim at this angle (APE-274):
            // the column's compliance referred to the rack goes with its
            // square.
            let per_rad = r.rate(controls.steering_wheel_angle);
            let mut column = self.column_compliance;
            if r.progressive.is_some() {
                let k = p.steering.stiffness.expect("a compliance");
                (shared, column) = (k.compliance(per_rad).0, k.column_compliance(per_rad));
            }
            let force = [FL, FR].map(|i| out.corners[i].kingpin_moment * out.corners[i].kingpin_gear / per_rad);
            let a = dt / (COMPLIANCE_LAG + dt);
            // The assist pushes the rack below the column (APE-265): the
            // column twists under the driver's share only.
            let assisted = column * out.assist_torque / per_rad;
            for (k, i) in [FL, FR].into_iter().enumerate() {
                let target = shared * (force[0] + force[1]) - assisted + rod * force[k];
                let y = &mut self.corners[i].rack_yield;
                *y += a * (target - *y);
            }
        }

        // Suspension forces first: the anti-roll bars need both sides.
        let stops: [f64; 4] = std::array::from_fn(|i| {
            let c = &self.corners[i];
            // The rubber's hysteresis force is exactly 0 without hysteresis;
            // its damping pushes only (APE-237), and is skipped without.
            let rubber = |b: BumpStop| {
                let f = b.force(c.travel) + c.rubber;
                if b.damping > 0.0 { (f + b.damping_force(c.travel, c.travel_rate)).max(0.0) } else { f }
            };
            c.bump_stop.map_or(0.0, rubber) + c.droop_limit.map_or(0.0, |d| d.force(c.travel, c.travel_rate))
        });
        let suspension: [f64; 4] = std::array::from_fn(|i| {
            let c = &self.corners[i];
            let other = &self.corners[i ^ 1];
            let damping = if c.travel_rate > 0.0 { c.bump } else { c.rebound };
            c.preload + c.wheel_rate * c.travel + damping * c.travel_rate + c.anti_roll * (c.travel - other.travel) + stops[i]
        });

        // Unsprung masses along their travel. Generalised force: the tire
        // force through the contact patch's motion, the half-shaft torque
        // through the upright's pitch (driven wheels: anti-squat at the
        // rear, anti-lift on power at the front; the brakes are outboard,
        // so their torque stays inside the corner), and gravity less the
        // body's acceleration on the unsprung mass. The body gets the tire
        // force at the contact patch less the unsprung masses' relative
        // inertia; the link and spring forces are internal.
        for i in 0..4 {
            let c = &mut self.corners[i];
            let j = travel_dir[i];
            let shaft = out.drivetrain.wheel_torques[i];
            let generalised = tire_force[i].dot(j)
                + shaft * pitch_rate[i]
                + c.unsprung_mass * (gravity - self.prev_accel).dot(j);
            let accel = (generalised - suspension[i]) / (c.unsprung_mass * j.length_squared());
            c.travel_rate += accel * dt;
            let moved = c.travel_rate * dt;
            c.travel += moved;
            if let Some(b) = c.bump_stop.filter(|b| b.hysteresis > 0.0) {
                c.rubber = b.hysteresis_force(c.rubber, c.travel, moved);
            }

            let f = tire_force[i] - j * (c.unsprung_mass * accel);
            force += f;
            torque += (contact[i] - self.position).cross(f);
            out.corners[i].suspension_force = suspension[i];
            out.corners[i].stop_force = stops[i];
        }

        // Aero (no wind). Drag against the motion, through the CG or at
        // `drag_height`; downforce along the body's -z above each axle. The
        // map (if any) sets the coefficients from this step's attitude.
        let speed = self.velocity.length();
        let share = std::mem::replace(&mut self.drag_share, 1.0);
        let (attitude, axle_line) =
            if p.aero.map.is_some() { self.aero_attitude(&contact, &normal) } else { (AeroAttitude::default(), [0.0; 2]) };
        let coefficients = p.aero.coefficients(&attitude);
        out.aero.attitude = attitude;
        out.aero.axle_line_height = axle_line;
        out.aero.coefficients = coefficients;
        let drag = self.velocity * (-0.5 * AIR_DENSITY * coefficients.drag * share * speed);
        out.aero.drag = drag.length();
        force += drag;
        if let Some(h) = p.aero.drag_height {
            torque += rot.mul_vec(Vec3::new(0.0, 0.0, h - p.mass.cg_height)).cross(drag);
        }
        if coefficients.total() > 0.0 {
            let q = 0.5 * AIR_DENSITY * speed * speed;
            let wb = p.geometry.wheelbase;
            let wf = p.mass.weight_front;
            for (k, (area, x)) in [(coefficients.front, wb * (1.0 - wf)), (coefficients.rear, -wb * wf)].into_iter().enumerate() {
                let f = body_up * (-q * area);
                out.aero.downforce[k] = q * area;
                force += f;
                torque += rot.mul_vec(Vec3::new(x, 0.0, 0.0)).cross(f);
            }
        }

        // The floor on the ground (a `[plank]` only).
        let (plank, moment, work) = self.plank_force(&mut out.aero);
        force += plank;
        torque += moment;
        // The skids wear by their load times sliding speed (APE-236).
        if let Some(rate) = p.plank.as_ref().and_then(PlankParams::wear_depth_per_n_m) {
            for (w, work) in self.plank_wear.iter_mut().zip(work) {
                *w += rate * work * dt;
            }
        }
        out.aero.plank_wear = self.plank_wear.iter().copied().fold(0.0, f64::max);

        // Contact from outside, for this step only.
        let (outside, moment) = std::mem::replace(&mut self.external, (Vec3::ZERO, Vec3::ZERO));
        force += outside;
        torque += moment;

        // Integrate: linear in world, angular in body (Euler's equations),
        // about the CG. With fuel aboard the CG is `lever` from the
        // reference point: the moments move to it (gravity, which acts
        // there, was never in them), and the reference point follows the
        // CG's motion. No fuel: the lever is zero and skipped (exact).
        let lever = (self.mass.cg != Vec3::ZERO).then(|| rot.mul_vec(self.mass.cg));
        if let Some(l) = lever {
            torque -= l.cross(force - gravity * mass);
            self.velocity += omega_world.cross(l); // the CG's
            if self.cg_rate != Vec3::ZERO {
                self.velocity += rot.mul_vec(self.cg_rate); // the fuel's swing
            }
            self.position += l;
        }
        self.prev_accel = force / mass;
        out.acceleration = rot.transpose().mul_vec(self.prev_accel - gravity);
        self.velocity += self.prev_accel * dt;
        self.position += self.velocity * dt;

        let tau = rot.transpose().mul_vec(torque);
        let w = self.angular_velocity;
        let i = self.mass.inertia;
        let iw = Vec3::new(i.x * w.x, i.y * w.y, i.z * w.z);
        let net = tau - w.cross(iw);
        self.angular_velocity += Vec3::new(net.x / i.x, net.y / i.y, net.z / i.z) * dt;
        self.orientation = self.orientation.integrate(self.angular_velocity, dt);
        // The fuel sloshes under this step's specific force (APE-220): its
        // centre of mass moves in the body, the fuel load unchanged, and
        // the CG with it.
        let mut cg = self.mass.cg;
        let mut slosh_at = None;
        if let (Some(t), Some(fuel), Some(f)) = (&mut self.tank, self.fuel, &p.fuel)
            && let (Some(box_), Some(floor)) = (&f.tank, p.tank_floor())
        {
            let litres = fuel / f.density_kg_per_l;
            let at = |t: &FuelInTank| t.centre(box_, litres).map(|[x, y, z]| floor + Vec3::new(x, y, z));
            let before = at(t);
            t.slosh(box_, litres, [out.acceleration.x, out.acceleration.y, out.acceleration.z], dt);
            let after = at(t);
            if let (Some(a), Some(b)) = (before, after) {
                let share = (self.mass.mass - p.mass.mass) / self.mass.mass;
                cg += (b - a) * share;
                self.cg_rate = (b - a) * (share / dt);
                let rest = p.fuel_position_at(fuel).expect("a tank");
                out.fuel_tank.slosh = [b.x - rest.x, b.y - rest.y];
                out.fuel_tank.height = b.z - floor.z;
            } else {
                self.cg_rate = Vec3::ZERO;
            }
            slosh_at = after;
        }
        if lever.is_some() {
            // Back from the CG to the reference point, at the new attitude
            // (and the fuel's new place: the chassis recoils).
            let l = self.orientation.rotate(cg);
            self.position -= l;
            self.velocity -= self.orientation.rotate(self.angular_velocity).cross(l);
            if self.cg_rate != Vec3::ZERO {
                self.velocity -= self.orientation.rotate(self.cg_rate);
            }
        }
        // The mass properties for the fuel left (the burned fuel leaves
        // with the car's velocity), where it has sloshed to.
        if let Some(fuel) = self.fuel {
            self.mass = match slosh_at {
                Some(r) => p.mass_properties_at(fuel, r),
                None => p.mass_properties(fuel),
            };
        }
        if self.fuel.is_none_or(|f| f == 0.0) {
            self.cg_rate = Vec3::ZERO;
        }

        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::steering::SteeringStiffness;
    use std::path::Path;

    fn new_car() -> Car {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        Car::new(CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car data"))
    }

    fn car_with(edit: impl FnOnce(&mut crate::CarParams)) -> Car {
        let mut def = new_car().definition().clone();
        edit(&mut def.params);
        Car::new(def)
    }

    fn weight(car: &Car) -> f64 {
        car.definition().params.mass.mass * GRAVITY
    }

    /// The state digest follows the state: equal for a clone and for the
    /// same inputs run twice, different after a step, a one-ulp change in a
    /// velocity, or a tire temperature; blind to the surface it drives on
    /// until that changes the motion.
    #[test]
    fn state_digest_tracks_every_bit_of_state() {
        let mut a = new_car();
        let d0 = a.state_digest();
        assert_eq!(a.clone().state_digest(), d0);
        let c = Controls { steering_wheel_angle: 0.2, throttle: 0.5, ..Default::default() };
        let mut b = new_car();
        for _ in 0..500 {
            a.step(&c, 1e-3);
            b.step(&c, 1e-3);
        }
        assert_ne!(a.state_digest(), d0);
        assert_eq!(a.state_digest(), b.state_digest());
        let mut nudged = a.clone();
        nudged.velocity.y = f64::from_bits(nudged.velocity.y.to_bits() ^ 1);
        assert_ne!(nudged.state_digest(), a.state_digest());
        let mut warmer = a.clone();
        let mut t = warmer.tire_temperatures();
        t[RR].carcass += 1e-9;
        warmer.set_tire_states(t);
        assert_ne!(warmer.state_digest(), a.state_digest());
        let mut elsewhere = a.clone();
        elsewhere.set_surface(Arc::new(FlatGround));
        assert_eq!(elsewhere.state_digest(), a.state_digest());
    }

    fn fz(out: &CarOutput) -> [f64; 4] {
        out.corners.map(|c| c.fz)
    }

    /// Hold `speed` with a simple throttle controller and a fixed steering
    /// angle; returns the last output after `seconds`.
    fn drive(car: &mut Car, speed: f64, sw: f64, seconds: f64, dt: f64) -> CarOutput {
        let mut out = CarOutput::default();
        for _ in 0..(seconds / dt).round() as usize {
            let err = speed - car.body_velocity().x;
            let controls = Controls {
                steering_wheel_angle: sw,
                throttle: (0.5 * err).clamp(0.0, 1.0),
                brake: (-0.5 * err).clamp(0.0, 1.0),
                clutch: None,
            };
            out = car.step(&controls, dt);
        }
        out
    }

    #[test]
    fn settles_at_rest_with_static_weight_split() {
        let mut car = new_car();
        let mut out = CarOutput::default();
        for _ in 0..3000 {
            out = car.step(&Controls::default(), 1e-3);
        }
        let f = fz(&out);
        let total: f64 = f.iter().sum();
        assert!((total / weight(&car) - 1.0).abs() < 1e-3, "total load {total}");
        assert!(((f[FL] + f[FR]) / total - 0.40).abs() < 1e-3);
        assert!(car.velocity.length() < 1e-4, "creeping at {:?}", car.velocity);
        assert!((car.position.z - 0.30).abs() < 1e-3, "ride height {}", car.position.z);
    }

    fn av21() -> Car {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        Car::new(CarDefinition::load(&data, "cars/av21.toml").expect("av21"))
    }

    /// Both car files solve their suspension in 3D (APE-73): the FF1600
    /// builds its hardpoints from its linkage and tie rods (ride height its
    /// linear values to 1e-9), the AV-21 gives them as points (within the
    /// loader's tolerance of its linear values). Given points must also put
    /// the steering axis where `[steering]` says.
    #[test]
    fn car_files_solve_their_suspension_in_3d() {
        for (car, tol) in [(new_car(), 1e-9), (av21(), 2e-3)] {
            let p = &car.definition().params;
            for i in 0..4 {
                let k = car.corner_kinematics(i);
                assert!(k.is_spatial(), "corner {i}");
                let (front, left) = (i < RL, i % 2 == 0);
                let axle = if front { &p.front } else { &p.rear };
                let lin = axle.geometry(if front { p.geometry.track_front } else { p.geometry.track_rear }).corner(front, left);
                let (a, b) = (lin.pose(0.0), k.pose(0.0));
                assert!((a.contact_rate - b.contact_rate).length() < tol, "corner {i}: {:?} vs {:?}", a.contact_rate, b.contact_rate);
                assert!((a.camber_rate - b.camber_rate).abs() < tol && (a.pitch_rate - b.pitch_rate).abs() < tol);
                assert!((a.steer_rate - b.steer_rate).abs() < tol, "corner {i}: bump steer {} vs {}", a.steer_rate, b.steer_rate);
            }
        }
        let mut def = av21().definition().clone();
        assert!(def.params.front.hardpoints.is_some() && def.check_steering_axis().is_ok());
        def.params.steering.caster_deg += 1.0;
        let e = def.check_steering_axis().unwrap_err();
        assert!(e.contains("caster_deg = 7.99") && e.contains("[steering] must match"), "{e}");
    }

    /// The AV-21 (APE-171): static corner loads from its weight split, and
    /// at 75 m/s each axle carries its own downforce plus the drag's
    /// pitching moment (drag above the CG lifts the nose, loading the rear).
    /// The downforce is the aero map's at the ride height the car measured.
    #[test]
    fn av21_downforce_loads_each_axle() {
        let mut car = av21();
        let p = car.definition().params.clone();
        let w = weight(&car);
        let mut out = CarOutput::default();
        for _ in 0..3000 {
            out = car.step(&Controls::default(), 1e-3);
        }
        let f = fz(&out);
        let (front, rear) = (f[FL] + f[FR], f[RL] + f[RR]);
        println!("static per wheel: front {:.0} N, rear {:.0} N", front / 2.0, rear / 2.0);
        assert!((front / (w * p.mass.weight_front) - 1.0).abs() < 2e-3, "front {front}");
        assert!((rear / (w * (1.0 - p.mass.weight_front)) - 1.0).abs() < 2e-3, "rear {rear}");

        // Coast at 75 m/s, clutch down, and average the last 100 ms.
        car.set_speed(75.0);
        let coast = Controls { clutch: Some(1.0), ..Default::default() };
        let (mut sum, mut speed, mut area, mut n) = ([0.0; 2], 0.0, [0.0; 3], 0.0);
        for i in 0..600 {
            let o = car.step(&coast, 1e-3);
            if i >= 500 {
                sum[0] += o.corners[FL].fz + o.corners[FR].fz;
                sum[1] += o.corners[RL].fz + o.corners[RR].fz;
                speed += car.body_velocity().x;
                let c = o.aero.coefficients;
                area = [area[0] + c.front, area[1] + c.rear, area[2] + c.drag];
                n += 1.0;
            }
        }
        let (front, rear, v) = (sum[0] / n, sum[1] / n, speed / n);
        let area = area.map(|c| c / n);
        let q = 0.5 * AIR_DENSITY * v * v;
        let drag = q * area[2];
        let pitch = drag * (p.aero.drag_height.unwrap() - p.mass.cg_height) / p.geometry.wheelbase;
        let want_front = w * p.mass.weight_front + q * area[0] - pitch;
        let want_rear = w * (1.0 - p.mass.weight_front) + q * area[1] + pitch;
        println!(
            "at {v:.1} m/s per wheel: front {:.0} N (want {:.0}), rear {:.0} N (want {:.0}); drag {drag:.0} N; ClA {:.3} / {:.3}",
            front / 2.0,
            want_front / 2.0,
            rear / 2.0,
            want_rear / 2.0,
            area[0],
            area[1]
        );
        assert!((front / want_front - 1.0).abs() < 0.02, "front {front} want {want_front}");
        assert!((rear / want_rear - 1.0).abs() < 0.02, "rear {rear} want {want_rear}");
    }

    /// APE-187: at rest the AV-21 measures its design ride heights and sees
    /// the car file's coefficients; at 75 m/s the downforce squashes it, so
    /// it rides lower with more downforce; full braking from there pitches
    /// it nose down and moves the balance forward.
    #[test]
    fn av21_aero_follows_ride_height_and_pitch() {
        let mut car = av21();
        let p = car.definition().params.clone();
        let map = p.aero.map.clone().expect("the AV-21 has an aero map");
        let mut out = CarOutput::default();
        for _ in 0..3000 {
            out = car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
        }
        let a = out.aero.attitude;
        println!("at rest: ride height {:.2} / {:.2} mm", a.ride_height[0] * 1e3, a.ride_height[1] * 1e3);
        for k in 0..2 {
            assert!((a.ride_height[k] - map.ride_height[k]).abs() < 2e-4, "ride height {:?}", a.ride_height);
        }
        assert!(a.yaw < 1e-3 && a.roll < 1e-6, "{a:?}");
        let rest = out.aero.coefficients;
        assert!((rest.total() / p.aero.downforce_area() - 1.0).abs() < 0.01, "{rest:?}");

        car.set_speed(75.0);
        for _ in 0..600 {
            out = car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
        }
        let (fast, c) = (out.aero.attitude, out.aero.coefficients);
        println!(
            "75 m/s: ride height {:.1} / {:.1} mm, ClA {:.3} ({:.1} % front)",
            fast.ride_height[0] * 1e3,
            fast.ride_height[1] * 1e3,
            c.total(),
            c.front_share() * 100.0
        );
        assert!(fast.ride_height[0] < a.ride_height[0] - 0.005 && fast.ride_height[1] < a.ride_height[1] - 0.005);
        assert!(c.total() > 1.03 * rest.total(), "{c:?}");

        let mut balance: f64 = 0.0;
        for _ in 0..500 {
            out = car.step(&Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() }, 1e-3);
            balance = balance.max(out.aero.coefficients.front_share());
        }
        let b = out.aero.attitude;
        println!(
            "braking: ride height {:.1} / {:.1} mm, balance up to {:.1} % front",
            b.ride_height[0] * 1e3,
            b.ride_height[1] * 1e3,
            balance * 100.0
        );
        assert!(b.ride_height[0] < fast.ride_height[0] && b.ride_height[1] > fast.ride_height[1], "pitches nose down");
        assert!(balance > c.front_share() + 0.01, "balance {balance}");
    }

    /// A crest of radius `radius` [m] over x = 0, running along x.
    #[derive(Debug)]
    struct Crest {
        radius: f64,
    }

    impl Surface for Crest {
        fn contact(&self, p: Vec3) -> SurfaceContact {
            SurfaceContact {
                point: Vec3::new(p.x, p.y, -p.x * p.x / (2.0 * self.radius)),
                normal: Vec3::new(p.x / self.radius, 0.0, 1.0).try_normalize().unwrap(),
                properties: apex_core::surface::SurfaceProperties::ASPHALT,
            }
        }
    }

    /// The floor sees the ground under it (APE-211): over a crest the
    /// ride height between the axles is lower than the line through the
    /// axles' contact patches says, by the crest's sagitta there; at the
    /// axles the two agree.
    #[test]
    fn ride_height_sees_a_crest_between_the_axles() {
        let radius = 60.0;
        let mut def = av21().definition().clone();
        let wb = def.params.geometry.wheelbase;
        let xs = [wb / 3.0, 2.0 * wb / 3.0];
        let map = def.params.aero.map.as_mut().expect("map");
        map.reference_x = Some(xs);
        let mut car = Car::new(def);
        car.set_surface(Arc::new(Crest { radius }));
        // The crest's top midway between the axles.
        let front_axle = wb * (1.0 - car.definition().params.mass.weight_front);
        car.place(0.5 * wb - front_axle, 0.0, 0.0);
        let mut out = CarOutput::default();
        for _ in 0..2000 {
            out = car.step(&Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() }, 1e-3);
        }
        let a = &out.aero;
        for k in 0..2 {
            // The parabola's sagitta below the chord between the axles.
            let sagitta = xs[k] * (wb - xs[k]) / (2.0 * radius);
            let seen = a.axle_line_height[k] - a.attitude.ride_height[k];
            println!(
                "{} reference: {:.1} mm over the ground, {:.1} mm against the axle line; sagitta {:.1} mm",
                ["front", "rear"][k],
                a.attitude.ride_height[k] * 1e3,
                a.axle_line_height[k] * 1e3,
                sagitta * 1e3
            );
            assert!((seen - sagitta).abs() < 5e-4, "{seen} against {sagitta}");
        }
        assert_eq!(a.plank_skids, 0, "clear of the crest at rest");

        // At the axles (the AV-21's own reference points) they agree.
        let mut car = av21();
        car.set_surface(Arc::new(Crest { radius }));
        car.place(0.5 * wb - front_axle, 0.0, 0.0);
        for _ in 0..2000 {
            out = car.step(&Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() }, 1e-3);
        }
        for k in 0..2 {
            let gap = out.aero.axle_line_height[k] - out.aero.attitude.ride_height[k];
            assert!(gap.abs() < 5e-4, "{gap}");
        }
    }

    /// A car pushed onto its floor rests on the plank (APE-211): the
    /// skids carry what the tires do not, the floor stops ~2 mm into the
    /// ground and the skids drag at their friction; without a plank it
    /// sinks through the road.
    #[test]
    fn pushed_onto_its_floor_it_rests_on_the_plank() {
        let push = 30_000.0; // N, down through the reference point
        let run = |plank: bool| {
            let mut def = av21().definition().clone();
            if !plank {
                def.params.plank = None;
            }
            let mut car = Car::new(def);
            let mut out = CarOutput::default();
            for _ in 0..1000 {
                out = car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
            }
            let rest = out.aero.attitude.ride_height;
            for _ in 0..2000 {
                car.apply_external(Vec3::new(0.0, 0.0, -push), Vec3::ZERO);
                out = car.step(&Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() }, 1e-3);
            }
            (car, out, rest)
        };
        let (car, out, rest) = run(true);
        let a = &out.aero;
        let tires: f64 = out.corners.iter().map(|c| c.fz).sum();
        println!(
            "pushed {push:.0} N: ride height {:.1} / {:.1} mm (rest {:.1} / {:.1}), tires {tires:.0} N, plank {:.0} N on {} skids",
            a.attitude.ride_height[0] * 1e3,
            a.attitude.ride_height[1] * 1e3,
            rest[0] * 1e3,
            rest[1] * 1e3,
            a.plank_force,
            a.plank_skids
        );
        assert!(a.plank_skids >= 2 && a.plank_force > 5000.0, "{a:?}");
        // At rest: the tires and the plank carry the weight and the push.
        let weight = weight(&car);
        assert!(((tires + a.plank_force) / (weight + push) - 1.0).abs() < 0.01, "{tires} + {} against {}", a.plank_force, weight + push);
        assert!(a.attitude.ride_height.iter().all(|h| *h > -0.004), "{:?}", a.attitude.ride_height);
        assert!(car.velocity.length() < 0.01);

        let (_, sunk, _) = run(false);
        println!("without a plank: {:.1} / {:.1} mm", sunk.aero.attitude.ride_height[0] * 1e3, sunk.aero.attitude.ride_height[1] * 1e3);
        assert_eq!((sunk.aero.plank_force, sunk.aero.plank_skids), (0.0, 0));
        let lowest = |o: &CarOutput| o.aero.attitude.ride_height[0].min(o.aero.attitude.ride_height[1]);
        assert!(lowest(&sunk) < lowest(&out) - 0.003, "sinks lower without the plank");
    }

    /// Scraping along, the skids drag at their friction coefficient.
    #[test]
    fn a_scraping_plank_drags() {
        let mut car = av21();
        let coast = Controls { clutch: Some(1.0), ..Default::default() };
        for _ in 0..1000 {
            car.step(&coast, 1e-3);
        }
        car.set_speed(10.0);
        let mut out = CarOutput::default();
        for _ in 0..300 {
            car.apply_external(Vec3::new(0.0, 0.0, -30_000.0), Vec3::ZERO);
            out = car.step(&coast, 1e-3);
        }
        let a = &out.aero;
        let mu = car.definition().params.plank.as_ref().unwrap().friction;
        assert!(a.plank_force > 5000.0, "{a:?}");
        assert!((a.plank_friction / (mu * a.plank_force) - 1.0).abs() < 0.01, "{} against {}", a.plank_friction, mu * a.plank_force);
    }

    /// A scraping plank wears by Archard's law (APE-236): the volume lost
    /// is k times the load times the distance slid, the friction power
    /// over mu; the scrape is reported where the skids touch the ground,
    /// sliding the way the car goes. A worn skid stands higher: pushed
    /// onto its plank, a car with 2 mm worn off every skid sits ~2 mm
    /// lower. The wear is state (in the digest) and survives a restore.
    #[test]
    fn a_scraping_plank_wears_and_stands_higher() {
        let mut car = av21();
        let plank = car.definition().params.plank.clone().unwrap();
        let coast = Controls { clutch: Some(1.0), ..Default::default() };
        for _ in 0..1000 {
            car.step(&coast, 1e-3);
        }
        assert_eq!(car.plank_wear(), &[0.0; 3]);
        let digest = car.state_digest();
        car.set_speed(30.0);
        let (mut slid_work, mut steps_touching) = (0.0, 0);
        let mut out = CarOutput::default();
        for _ in 0..300 {
            car.apply_external(Vec3::new(0.0, 0.0, -30_000.0), Vec3::ZERO);
            out = car.step(&coast, 1e-3);
            // Load times sliding speed: friction power over mu (the creep
            // smoothing is ~1e-6 of it at these speeds).
            slid_work += out.aero.plank_power / plank.friction * 1e-3;
            steps_touching += usize::from(out.aero.plank_skids > 0);
        }
        let lost = car.plank_lost();
        let expected = plank.wear_mm3_per_n_m.unwrap() * 1e-9 * slid_work;
        println!("scraped {steps_touching} ms: lost {:.2} mm^3 (expected {:.2}), wear {:?} um", lost * 1e9, expected * 1e9, car.plank_wear().iter().map(|w| w * 1e6).collect::<Vec<_>>());
        assert!(steps_touching > 200 && lost > 0.0, "{steps_touching} {lost}");
        assert!((lost / expected - 1.0).abs() < 0.01, "{lost} against {expected}");
        let a = &out.aero;
        assert!((a.plank_wear - car.plank_wear().iter().copied().fold(0.0, f64::max)).abs() < 1e-15);
        assert!(a.plank_point.z.abs() < 0.005, "the scrape is on the ground: {:?}", a.plank_point);
        let along = (a.plank_point - car.position).dot(car.orientation.rotate(Vec3::X));
        assert!(along.abs() < 2.0, "between the skids: {along}");
        assert!(a.plank_slide.x > 20.0 && a.plank_slide.y.abs() < 1.0, "slides the way the car goes: {:?}", a.plank_slide);
        assert_ne!(car.state_digest(), digest);
        // A restore of another car's (length) changes nothing; its own does.
        let worn = car.plank_wear().to_vec();
        let mut fresh = av21();
        fresh.set_plank_wear(&[1.0]);
        assert_eq!(fresh.plank_wear(), &[0.0; 3]);
        fresh.set_plank_wear(&worn);
        assert_eq!(fresh.plank_wear(), &worn[..]);

        // Worn skids stand higher: resting on them, the car sits lower.
        let rest = |wear: f64| {
            let mut car = av21();
            car.set_plank_wear(&[wear; 3]);
            let mut out = CarOutput::default();
            for _ in 0..1000 {
                out = car.step(&coast, 1e-3);
            }
            for _ in 0..2000 {
                car.apply_external(Vec3::new(0.0, 0.0, -30_000.0), Vec3::ZERO);
                out = car.step(&Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() }, 1e-3);
            }
            assert!(out.aero.plank_skids > 0);
            out.aero.attitude.ride_height
        };
        let (new, worn) = (rest(0.0), rest(0.002));
        println!("resting on the plank: new {:.2} / {:.2} mm, 2 mm worn {:.2} / {:.2} mm", new[0] * 1e3, new[1] * 1e3, worn[0] * 1e3, worn[1] * 1e3);
        // Not the whole 2 mm: lower, the tires take more of the push.
        for k in 0..2 {
            assert!((0.75..1.05).contains(&((new[k] - worn[k]) / 0.002)), "{new:?} {worn:?}");
        }
    }

    /// A map of ones is the degenerate map: the car moves bit for bit as
    /// with the fixed coefficients.
    #[test]
    fn aero_map_of_ones_changes_nothing() {
        let fixed = {
            let mut def = av21().definition().clone();
            def.params.aero.map = None;
            def
        };
        let mut ones = fixed.clone();
        let mut map = av21().definition().params.aero.map.clone().expect("map");
        for t in [&mut map.front, &mut map.rear] {
            t.iter_mut().flatten().for_each(|f| *f = 1.0);
        }
        (map.drag, map.yaw, map.roll) = (None, None, None);
        ones.params.aero.map = Some(map);
        let (mut a, mut b) = (Car::new(fixed), Car::new(ones));
        let c = Controls { steering_wheel_angle: 0.6, throttle: 1.0, ..Default::default() };
        for _ in 0..3000 {
            a.step(&c, 1e-3);
            b.step(&c, 1e-3);
        }
        assert!(a.velocity.length() > 5.0, "{:?}", a.velocity);
        assert_eq!(a.state_digest(), b.state_digest());
    }

    /// The AV-21 brakes harder at speed than slow, on its downforce: full
    /// pedal from 250 km/h, the first 50 km/h lost against the last 50.
    #[test]
    fn av21_brakes_harder_at_speed() {
        let mut car = av21();
        car.set_speed(250.0 / 3.6);
        let (mut t, mut distance, mut fast, mut slow) = (0.0, 0.0, None, None);
        while car.body_velocity().x > 0.05 && t < 10.0 {
            car.step(&Controls { brake: 1.0, ..Default::default() }, 1e-3);
            let kmh = car.body_velocity().x * 3.6;
            distance += car.body_velocity().x * 1e-3;
            t += 1e-3;
            if fast.is_none() && kmh <= 200.0 {
                fast = Some(t);
            }
            if slow.is_none() && kmh <= 60.0 {
                slow = Some(t);
            }
            if kmh <= 10.0 {
                slow = slow.map(|s| -(t - s));
                break;
            }
        }
        let decel = |dt: f64| 50.0 / 3.6 / dt / GRAVITY;
        let (fast, slow) = (decel(fast.unwrap()), decel(-slow.unwrap()));
        println!("250 km/h -> 10 km/h in {distance:.0} m, {t:.2} s; 250-200 km/h at {fast:.2} g, 60-10 km/h at {slow:.2} g");
        assert!(fast > 1.3 * slow, "250-200 km/h {fast:.2} g against 60-10 km/h {slow:.2} g");
    }

    #[test]
    fn parked_car_barely_moves_when_steered_to_lock() {
        // Steering at a stationary car twists the contact patches (bore
        // torque) and drags them across the road as they swing about the
        // steering axes (APE-72); with no brakes the car rolls a little
        // along its turning circle until the leftover carcass wind-up is
        // less than the rolling resistance holds (a tire at rest needs
        // Crr Fz R to start rolling, APE-227): 2.8 mm over 25 s (9 cm when
        // rolling resistance faded out at a standstill).
        let mut car = new_car();
        let start = car.position;
        for i in 0..25_000 {
            let sw = 3.0 * (f64::from(i) / 500.0).min(1.0); // ~0.5 s to lock
            car.step(&Controls { steering_wheel_angle: sw, ..Default::default() }, 1e-3);
        }
        let moved = (car.position - start).length();
        assert!(moved < 6e-3, "moved {moved} m");
        assert!(car.velocity.length() < 1e-3, "still moving at {:?}", car.velocity);
    }

    /// Rear wheel `i` of `car` at `travel`, turned about its ball joints'
    /// axis to `heading`, standing on level ground: its contact point
    /// relative to the upright's material point at the design patch (as the
    /// car places it, APE-240).
    fn rear_contact(car: &Car, i: usize, travel: f64, heading: f64) -> Vec3 {
        let c = &car.corners[i];
        let pose = c.kinematics.pose(travel);
        let a = pose.toe_axis.expect("3D rear");
        let upright = Quat::from_axis_angle(Vec3::Y, pose.pitch) * Quat::from_axis_angle(Vec3::X, -pose.camber);
        let (sg, cg) = c.camber.sin_cos();
        let axis = KingpinAxis::through(a.point, a.direction, upright.rotate(Vec3::new(0.0, sg, cg) * c.radius), upright.rotate(Vec3::new(0.0, cg, -sg)), c.radius);
        axis.steer(axis.solve(heading).0).on_ground(Vec3::Z).contact
    }

    /// The rear patch moves with the bump steer (APE-240): the toe link
    /// turns the upright about its ball joints, and the patch swings with
    /// it. In normal running it is tiny: under 0.03 mm over +-30 mm of
    /// travel on either car (FF1600 0.18 mrad of bump steer at 30 mm,
    /// AV-21 0.03 mrad).
    #[test]
    fn rear_patch_moves_with_bump_steer() {
        for (name, car) in [("FF1600", new_car()), ("AV-21", av21())] {
            for i in [RL, RR] {
                let mut worst: f64 = 0.0;
                for k in -6..=6 {
                    let q = f64::from(k) * 5e-3;
                    let pose = car.corners[i].kinematics.pose(q);
                    let unsteered = rear_contact(&car, i, q, 0.0);
                    let d = rear_contact(&car, i, q, pose.steer) - unsteered;
                    if i == RL && k % 2 == 0 {
                        println!("{name} RL {:+3.0} mm: bump steer {:+.3} mrad, patch {:+.4} {:+.4} {:+.5} mm", q * 1e3, pose.steer * 1e3, d.x * 1e3, d.y * 1e3, d.z * 1e3);
                    }
                    worst = worst.max(d.length());
                }
                assert!(worst > 1e-8 && worst < 3e-5, "{name} corner {i}: patch moved {worst} m");
            }
        }
    }

    /// A bent rear toe link (damage) turns the rear wheel about its ball
    /// joints, and its contact point swings with it (APE-240): 3 deg of toe
    /// moves the FF1600's rear patch a few millimetres. Before, it stayed
    /// where the straight wheel's was. The other rear wheel stays put (the
    /// body settles on the moved patch by under 0.1 mm).
    #[test]
    fn rear_patch_swings_with_a_bent_toe_link() {
        for (name, mut car) in [("FF1600", new_car()), ("AV-21", av21())] {
            let held = Controls { brake: 0.5, ..Default::default() };
            let mut out = CarOutput::default();
            for _ in 0..2000 {
                out = car.step(&held, 1e-3);
            }
            let patch = |car: &Car, out: &CarOutput, i: usize| {
                car.pose().inverse_transform_point(out.corners[i].contact) - car.corners[i].kinematics.pose(out.corners[i].travel).contact
            };
            let before = [patch(&car, &out, RL), patch(&car, &out, RR)];
            let toe = 3f64.to_radians();
            car.set_damage(true);
            car.bend(RL, toe);
            for _ in 0..3000 {
                out = car.step(&held, 1e-3);
            }
            let moved = patch(&car, &out, RL) - before[0];
            let other = patch(&car, &out, RR) - before[1];
            let q = out.corners[RL].travel;
            let heading = car.corners[RL].kinematics.pose(q).steer;
            let expected = rear_contact(&car, RL, q, heading + toe) - rear_contact(&car, RL, q, heading);
            println!("{name}: 3 deg of toe moves the RL patch {:.3?} mm (axis {:.3?} mm); RR {:.4?} mm", moved * 1e3, expected * 1e3, other * 1e3);
            assert!(expected.x.hypot(expected.y) > 1e-3, "{name}: {expected:?}");
            // Along the ground: the body settles a little on the moved
            // patch, and the contact point reported is on the ground.
            let flat = |v: Vec3| v.x.hypot(v.y);
            assert!(flat(moved - expected) < 0.05 * flat(expected), "{name}: moved {moved:?}, axis {expected:?}");
            assert!(flat(other) < 0.02 * flat(expected), "{name}: RR moved {other:?}");
        }
    }

    /// Each wheel stands on its lowest point (APE-227): braking, the anti
    /// geometry pitches the uprights, and the point the tire force acts at
    /// stays under the hub fore and aft. Before, it was the upright's
    /// material point that was lowest at design, R sin(pitch) away
    /// (1.5 mm at 20 mm of travel).
    #[test]
    fn wheels_stand_on_their_lowest_point() {
        let mut car = new_car();
        car.set_speed(25.0);
        for k in 0..400 {
            let pose = car.pose();
            let out = car.step(&Controls { brake: 0.8, ..Default::default() }, 1e-3);
            if k < 399 {
                continue;
            }
            for i in 0..4 {
                let c = &car.corners[i];
                let kp = c.kinematics.pose(out.corners[i].travel);
                let upright = Quat::from_axis_angle(Vec3::Y, kp.pitch) * Quat::from_axis_angle(Vec3::X, -kp.camber);
                let hub = c.anchor + kp.contact + upright.rotate(Vec3::new(0.0, c.camber.sin(), c.camber.cos()) * c.radius);
                // Ahead along the ground (the body pitches on the brakes).
                let ahead = upright.rotate(Vec3::Y).cross(pose.inverse_transform_vector(Vec3::Z)).try_normalize().unwrap();
                let patch = pose.inverse_transform_point(out.corners[i].contact) - hub;
                let material = c.radius * kp.pitch.sin();
                println!("corner {i}: travel {:.1} mm, patch {:.3} mm ahead of the hub (material point {:.3} mm)", kp.travel * 1e3, patch.dot(ahead) * 1e3, -material * 1e3);
                assert!(material.abs() > 2e-4, "corner {i}: upright pitched {} rad", kp.pitch);
                assert!(patch.dot(ahead).abs() < 0.1 * material.abs(), "corner {i}: patch {patch:?} from the hub");
            }
        }
    }

    /// Flat ground with next to no grip: only vertical forces act.
    fn ice() -> Arc<dyn Surface> {
        Arc::new(Plane { grade: 0.0, properties: apex_core::surface::SurfaceProperties { grip: 1e-6, rolling_resistance: 0.0 } })
    }

    /// The car's potential energy [J]: gravity on the whole mass and on
    /// each unsprung mass along its travel (as the body carries it), the
    /// springs from their preload, the anti-roll bars and the tires.
    fn potential_energy(car: &Car, out: &CarOutput) -> f64 {
        let mut e = car.mass.mass * GRAVITY * car.position.z;
        for (i, c) in car.corners.iter().enumerate() {
            let t = c.travel;
            e += (c.preload + c.unsprung_mass * GRAVITY) * t + 0.5 * c.wheel_rate * t * t;
            e += 0.5 * out.corners[i].fz * out.corners[i].fz / c.tire_rate;
            if i % 2 == 0 {
                let roll = t - car.corners[i + 1].travel;
                e += 0.5 * c.anti_roll * roll * roll;
            }
        }
        e
    }

    /// Steering a parked car on ice (APE-72): the wheels turning about
    /// their leaning axes push their contact points down, so the car rises,
    /// and the rack's work against the vertical-load moments is what that
    /// stores (gravity, springs, tires). Before, the moment was there and
    /// the lift was not: the work went nowhere. Back at centre it all
    /// returns. Any car: the FF1600 in 3D, linear and front-driven; the
    /// AV-21. The contact point the car reports swings as the kingpin
    /// geometry puts it. With the moment on the ground normal and the
    /// wheel standing on its lowest point towards the ground (APE-227) the
    /// work and the energy agree to 0.03 % (0.8 % with the ground taken
    /// level in the body frame).
    #[test]
    fn steering_at_rest_lifts_the_car_by_the_work_it_takes() {
        for (name, mut car) in [
            ("FF1600", new_car()),
            ("FF1600 linear", linear_car()),
            ("FF1600 front drive", layout_car(DriveLayout::Front)),
            ("AV-21", av21()),
        ] {
            car.set_surface(ice());
            let s = &car.definition().params.steering;
            let lock = s.lock();
            let mut out = CarOutput::default();
            for _ in 0..3000 {
                out = car.step(&Controls::default(), 1e-3);
            }
            let (e0, z0, travel0) = (potential_energy(&car, &out), car.position.z, out.corners.map(|c| c.travel));
            let patch0 = car.pose().inverse_transform_point(out.corners[FL].contact);
            // Out to lock in 6 s and hold, back in 6 s and hold: the rack's
            // work through each wheel's vertical-load moment.
            let (mut work, mut prev, mut peak) = (0.0, 0.0, (0.0, 0.0, 0.0));
            for k in 0..16_000 {
                let sw = lock * (f64::from(k) / 6000.0).min(1.0) * (1.0 - (f64::from(k - 8000) / 6000.0).clamp(0.0, 1.0));
                out = car.step(&Controls { steering_wheel_angle: sw, ..Default::default() }, 1e-3);
                // The vertical load's moment, as the car takes it: on the
                // ground normal, through the wheel's lowest point towards
                // the ground (on ice the tire's camber Mz is left over, APE-228).
                let ground = car.pose().inverse_transform_vector(Vec3::Z);
                for i in [FL, FR] {
                    let axis = car.kingpin(i).expect("front kingpin");
                    let wheel = axis.steer(axis.solve(out.corners[i].steer_angle).0).on_ground(ground);
                    work -= axis.moment_of(&wheel, ground * out.corners[i].fz, ground, 0.0) * out.corners[i].kingpin_gear * (sw - prev);
                }
                prev = sw;
                if k == 7999 {
                    peak = (potential_energy(&car, &out) - e0, work, car.position.z - z0);
                    let axis = car.kingpin(FL).unwrap();
                    let ground = car.pose().inverse_transform_vector(Vec3::Z);
                    let shift = axis.steer(axis.solve(out.corners[FL].steer_angle).0).on_ground(ground).contact;
                    let patch = car.pose().inverse_transform_point(out.corners[FL].contact) - patch0;
                    let pose = car.corners[FL].kinematics.pose(out.corners[FL].travel);
                    let moved = patch - pose.contact - shift;
                    assert!(moved.x.hypot(moved.y) < 2e-4, "{name}: patch moved {patch:?}, kingpin {shift:?}");
                }
            }
            let (stored, done, rose) = peak;
            println!("{name}: rack work {done:.3} J to lock, stored {stored:.3} J, CG rose {:.3} mm", rose * 1e3);
            assert!(rose > 1e-4, "{name}: rose {} mm", rose * 1e3);
            assert!(stored > 0.3 && (done / stored - 1.0).abs() < 0.003, "{name}: work {done} J, stored {stored} J");
            let back = potential_energy(&car, &out) - e0;
            assert!(back.abs() < 0.01 * stored && work.abs() < 0.01 * stored, "{name}: back at centre {back} J, net work {work} J");
            for (i, (t, t0)) in out.corners.map(|c| c.travel).iter().zip(travel0).enumerate() {
                assert!((t - t0).abs() < 1e-6, "{name}: corner {i} travel {t} vs {t0}");
            }
        }
    }

    /// Lock to lock and back at rest, `cycles` times (1.5 rad/s at the rim,
    /// 2 s at centre after each), on the brake pedal `brake` after 2 s to
    /// settle. Returns how far the car moved each cycle [m], where it ended
    /// relative to where it started, and how long each wheel turned under
    /// its brake [s].
    fn lock_to_lock(car: &mut Car, brake: f64, cycles: usize) -> (Vec<f64>, Vec3, [f64; 4]) {
        let s = &car.definition().params.steering;
        let lock = s.lock();
        let held = Controls { brake, ..Default::default() };
        for _ in 0..2000 {
            car.step(&held, 1e-3);
        }
        let start = car.position;
        let n = (lock / 1.5 / 1e-3) as usize;
        let (mut steps, mut slipping) = (Vec::new(), [0.0; 4]);
        for _ in 0..cycles {
            let before = car.position;
            let out_and_across = (0..3 * n).map(|k| if k < n { k as f64 / n as f64 } else { 2.0 - k as f64 / n as f64 });
            let back = (0..=n).map(|k| k as f64 / n as f64 - 1.0);
            for f in out_and_across.chain(back).chain(std::iter::repeat_n(0.0, 2000)) {
                car.step(&Controls { steering_wheel_angle: f * lock, ..held }, 1e-3);
                for (i, t) in slipping.iter_mut().enumerate() {
                    if car.wheel(i).omega() != 0.0 {
                        *t += 1e-3;
                    }
                }
            }
            steps.push((car.position - before).length());
        }
        (steps, car.position - start, slipping)
    }

    /// Lock to lock and back ten times at rest on a firm brake (APE-235),
    /// one that holds every wheel against the patches dragged over the
    /// road on the scrub radius: the car comes back to within half a
    /// millimetre. The patches keep some carcass wind-up, held by the
    /// brakes (and through the anti-dive it jacks the corners a little), so
    /// each cycle leaves the car slightly elsewhere, by less each time
    /// (FF1600 0.17 mm, then 0.12, 0.08 ... 0.01 mm): hysteresis settling,
    /// not a ratchet.
    #[test]
    fn steering_lock_to_lock_at_rest_returns_the_car() {
        for (name, mut car) in [("FF1600", new_car()), ("AV-21", av21())] {
            let (steps, d, slipping) = lock_to_lock(&mut car, 0.8, 10);
            println!("{name}: {:?} mm a cycle, {:?} mm net", steps.iter().map(|s| (s * 1e6).round() / 1e3).collect::<Vec<_>>(), d * 1e3);
            assert_eq!(slipping, [0.0; 4], "{name}: a brake slipped");
            assert!(d.x.hypot(d.y) < 6e-4 && d.z.abs() < 4e-4, "{name}: moved {:?} mm", d * 1e3);
            assert!(steps.windows(2).all(|w| w[1] < w[0]), "{name}: moved {steps:?} m a cycle");
            assert!(steps[9] < 2e-5 && steps[9] < 0.25 * steps[0], "{name}: moved {steps:?} m a cycle");
            assert!(car.velocity.length() < 1e-5, "{name}: still moving at {:?}", car.velocity);
        }
    }

    /// The same on a light brake (pedal 0.3, APE-235): the patch drag on the
    /// scrub radius (up to ~370 N m a front wheel on the FF1600, its full
    /// grip) is more than the brakes hold (193 N m front, 129 N m rear), so
    /// the wheels turn under them and the car shuffles along: an inchworm,
    /// stick and slip on the pads' Coulomb friction, at any step size.
    /// Mostly backwards (both patches move forward at lock with the trail,
    /// t (1 - cos delta)), and less each time: through the rack (APE-223,
    /// the inside wheel turns further at lock) the FF1600 moves 0.74 mm the
    /// first cycle and 0.52 mm the tenth, the AV-21 0.12 and 0.09 mm. With a
    /// fixed ratio and Ackermann it was 0.61 / 0.36 mm and ~0.04 mm, and
    /// 0.71 / 0.53 and 0.1 mm before the rolling resistance held a tire at
    /// rest (APE-227). With the steering yielding (APE-252) the FF1600
    /// moves 0.62 / 0.43 mm and the AV-21 0.04 / 0.003 (0.72 / 0.51 and
    /// 0.07 / 0.06 just before, rigid).
    #[test]
    fn steering_lock_to_lock_on_a_light_brake_shuffles_the_car() {
        for (name, mut car, most) in [("FF1600", new_car(), 8e-4), ("AV-21", av21(), 1.5e-4)] {
            let (steps, d, slipping) = lock_to_lock(&mut car, 0.3, 10);
            println!("{name}: {:?} mm a cycle, {:?} mm net, brakes slipped {slipping:?} s", steps.iter().map(|s| (s * 1e6).round() / 1e3).collect::<Vec<_>>(), d * 1e3);
            assert!(slipping[FL] > 1.0 && slipping[FR] > 1.0, "{name}: brakes slipped {slipping:?} s");
            let max = steps.iter().copied().fold(0.0, f64::max);
            assert!(max < most && steps[9] < 0.8 * max, "{name}: moved {steps:?} m a cycle");
            assert!(d.length() < 10.0 * most, "{name}: moved {:?} mm", d * 1e3);
            assert!(car.velocity.length() < 1e-5, "{name}: still moving at {:?}", car.velocity);
        }
    }

    /// The patch swings about the steering axis as the wheel turns: at rest
    /// on the brakes the wheel cannot roll it along, so it is dragged over
    /// the road on the scrub radius, and parking is heavier than with the
    /// car free to roll (where the patch's twist, and its drag across the
    /// wheel, are what resist).
    #[test]
    fn parking_on_the_brakes_is_heavier() {
        let effort = |brake: f64| {
            let mut car = new_car();
            let mut out = CarOutput::default();
            for k in 0..2100 {
                let sw = (f64::from(k - 1000).max(0.0) * 1e-3 * 90f64.to_radians()).min(100f64.to_radians());
                out = car.step(&Controls { steering_wheel_angle: sw, brake, ..Default::default() }, 1e-3);
            }
            out.steering_torque
        };
        let (free, braked) = (effort(0.0), effort(0.3));
        assert!(free < -8.0 && free > -11.0, "free to roll {free} N m");
        assert!(braked < 1.4 * free, "on the brakes {braked} N m, free {free} N m");
    }

    #[test]
    fn straight_line_stays_straight() {
        let mut car = new_car();
        car.set_speed(30.0);
        for _ in 0..3000 {
            car.step(&Controls::default(), 1e-3);
        }
        let v = car.body_velocity();
        assert!(v.y.abs() < 1e-9 && car.angular_velocity.z.abs() < 1e-9, "{v:?}");
        // Closed throttle in gear: drag, rolling resistance and engine braking.
        assert!(v.x > 24.0 && v.x < 29.0, "coasted to {}", v.x);
    }

    /// Full throttle from rest, upshifting at `shift_rpm`; returns the time to
    /// reach `target` m/s (or None) and the highest rpm seen.
    fn launch(car: &mut Car, target: f64, shift_rpm: f64, max_time: f64) -> (Option<f64>, f64) {
        let mut max_rpm: f64 = 0.0;
        let mut t = 0.0;
        while t < max_time {
            let out = car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
            max_rpm = max_rpm.max(out.drivetrain.rpm);
            if out.drivetrain.rpm > shift_rpm {
                car.shift_up();
            }
            t += 1e-3;
            if car.body_velocity().x >= target {
                return (Some(t), max_rpm);
            }
        }
        (None, max_rpm)
    }

    /// The FF1600 driving its fronts, or all four wheels through a
    /// clutch-pack centre differential (40 % front, the front final drive
    /// matched to its smaller tires).
    fn layout_car(layout: DriveLayout) -> Car {
        let mut def = new_car().definition().clone();
        let front_ratio = def.matched_front_ratio();
        let p = &mut def.params;
        p.driveline.layout = layout;
        // The mean torque only: these check the layouts' drivelines (no
        // chatter step to step), which the firing pulses would ripple.
        if let Some(c) = &mut p.engine.compression {
            c.firing_pulses = false;
        }
        if layout == DriveLayout::All {
            p.centre_diff = Some(crate::drivetrain::CentreDiffParams {
                preload: 50.0,
                power_ramp: 0.3,
                coast_ramp: 0.1,
                front_ratio,
                ..crate::drivetrain::CentreDiffParams::open(0.4)
            });
        }
        Car::new(def)
    }

    /// APE-209: front- and all-wheel drive idle without creeping, pull away
    /// and upshift to 100 km/h, cruise without the driveline chattering,
    /// and brake to a stop in gear (stalling, not creeping), at 1 kHz and
    /// at 360 Hz.
    #[test]
    fn front_and_all_wheel_drive_accelerate_brake_and_idle_without_creep() {
        for layout in [DriveLayout::Front, DriveLayout::All] {
            for dt in [1e-3, 1.0 / 360.0] {
                let steps = |s: f64| (s / dt).round() as usize;
                let driven = layout.driven();
                // Idle in first, automatic clutch open.
                let mut car = layout_car(layout);
                let mut out = CarOutput::default();
                for _ in 0..steps(3.0) {
                    out = car.step(&Controls::default(), dt);
                }
                assert!((out.drivetrain.rpm - 1000.0).abs() < 100.0, "{layout:?} dt {dt}: idle {} rpm", out.drivetrain.rpm);
                assert!(car.velocity.length() < 0.01, "{layout:?} dt {dt}: creeping at {:?}", car.velocity);

                // Full throttle, upshifts at 6500 rpm.
                let mut t = 0.0;
                while car.body_velocity().x < 100.0 / 3.6 && t < 15.0 {
                    let out = car.step(&Controls { throttle: 1.0, ..Default::default() }, dt);
                    for (i, (driven, torque)) in driven.iter().zip(out.drivetrain.wheel_torques).enumerate() {
                        assert!(*driven || torque == 0.0, "{layout:?}: undriven wheel {i} driven");
                    }
                    if out.drivetrain.rpm > 6500.0 {
                        car.shift_up();
                    }
                    t += dt;
                }
                // Front drive on 40 % of the weight spins its wheels at full
                // throttle (~10 s); all-wheel drive is as quick as the
                // rear-driven FF1600 (5.2 s; power-limited after first).
                println!("{layout:?} dt {dt}: 0-100 km/h {t:.2} s");
                let band = if layout == DriveLayout::Front { 7.0..12.0 } else { 4.0..5.5 };
                assert!(band.contains(&t), "{layout:?} dt {dt}: 0-100 km/h in {t:.2} s");

                // Cruise at 25 m/s: shaft and centre torques steady step to
                // step (no chatter).
                drive(&mut car, 25.0, 0.0, 4.0, dt);
                let (mut prev, mut jump): (Option<CarOutput>, f64) = (None, 0.0);
                for _ in 0..steps(0.5) {
                    let out = drive(&mut car, 25.0, 0.0, dt, dt);
                    if let Some(p) = prev {
                        let d = &out.drivetrain;
                        jump = jump
                            .max((d.shaft_torque - p.drivetrain.shaft_torque).abs())
                            .max((d.centre_torque - p.drivetrain.centre_torque).abs());
                        assert_eq!(d.centre_locked, p.drivetrain.centre_locked, "{layout:?} dt {dt}: centre toggles");
                    }
                    prev = Some(out);
                }
                assert!(jump < 2.0, "{layout:?} dt {dt}: driveline torque jumps {jump:.1} N m a step");

                // In second at 17 m/s, brakes on, clutch never pressed.
                let mut car = layout_car(layout);
                car.set_lever(Some(2));
                car.set_speed(17.0);
                // The dead crank stays at rest: before APE-261 it popped off
                // its rest angle every few seconds (shaft to -495 N m).
                let mut worst: f64 = 0.0;
                for i in 0..steps(6.0) {
                    out = car.step(&Controls { brake: 1.0, clutch: Some(0.0), ..Default::default() }, dt);
                    if i >= steps(3.0) {
                        worst = worst.max(out.drivetrain.shaft_torque.abs());
                    }
                }
                println!("{layout:?} dt {dt}: stopped in gear, shaft {:.2} N m at 6 s, worst {worst:.2} N m after 3 s", out.drivetrain.shaft_torque);
                assert!(out.drivetrain.stalled, "{layout:?} dt {dt}: {:?}", out.drivetrain);
                assert!(car.body_velocity().x.abs() < 0.05, "{layout:?} dt {dt}: creeping at {} m/s", car.body_velocity().x);
                assert!(out.drivetrain.shaft_torque.abs() < 50.0, "{layout:?} dt {dt}: shaft {}", out.drivetrain.shaft_torque);
                assert!(worst < 50.0, "{layout:?} dt {dt}: shaft reached {worst} N m at rest");
            }
        }
    }

    /// Front drive: the front half-shafts' torque reaches the column (each
    /// wheel's about its own kingpin; the two cancel in a straight line with
    /// an open diff), and its links carry the textbook anti-lift share of
    /// the front's unloading on power: negative (pro-lift) for the FF1600's
    /// side-view IC below the hub, positive with it raised above.
    #[test]
    fn front_drive_torque_acts_about_the_kingpins_and_anti_lifts_the_front() {
        let accelerate = |layout: DriveLayout, sv_ic_height: Option<f64>| {
            let mut car = layout_car(layout);
            let mut def = car.definition().clone();
            if let Some(h) = sv_ic_height {
                def.params.front.sv_ic_height = h;
                car = Car::new(def.clone());
            }
            let mut rest = CarOutput::default();
            for _ in 0..2000 {
                rest = car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
            }
            let mut car = Car::new(def.clone());
            let mut out = CarOutput::default();
            for _ in 0..1500 {
                out = car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
            }
            // The links' share of the front's change in load.
            let pair = |o: &CarOutput, f: fn(&CornerOutput) -> f64| f(&o.corners[FL]) + f(&o.corners[FR]);
            let dfz = pair(&out, |c| c.fz) - pair(&rest, |c| c.fz);
            let ds = pair(&out, |c| c.suspension_force) - pair(&rest, |c| c.suspension_force);
            let p = &def.params;
            let radius = def.front_tire.loaded_radius(rest.corners[FL].fz);
            let geometry = def.axle_geometry(true).anti_squat(radius, p.mass.cg_height, p.geometry.wheelbase);
            (out, 1.0 - ds / dfz, geometry)
        };
        let (fwd, measured, geometry) = accelerate(DriveLayout::Front, None);
        let torque = fwd.drivetrain.wheel_torques[FL];
        assert!(torque > 100.0, "{:?}", fwd.drivetrain);
        // Equal and opposite on the two sides: toe-in for positive
        // wheel-centre offset; nothing net at the rim.
        let [l, r] = [fwd.corners[FL].kingpin_moment, fwd.corners[FR].kingpin_moment];
        assert!(l < -1.0 && (l + r).abs() < 1e-6 * l.abs(), "kingpin moments {l} {r}");
        assert!(fwd.steering_torque.abs() < 1e-6 * l.abs(), "rim {}", fwd.steering_torque);
        // Rear drive at the same time puts much less on the fronts.
        let (rwd, ..) = accelerate(DriveLayout::Rear, None);
        assert!(rwd.corners[FL].kingpin_moment.abs() < 0.2 * l.abs(), "{}", rwd.corners[FL].kingpin_moment);
        // Anti-lift on power: links' share against the geometry (which
        // leaves out the unsprung masses' inertia), as built and raised.
        assert!(geometry < -0.3 && (measured - geometry).abs() < 0.1, "as built: {measured:.2} vs {geometry:.2}");
        let (_, measured, geometry) = accelerate(DriveLayout::Front, Some(0.45));
        assert!(geometry > 0.3 && (measured - geometry).abs() < 0.1, "raised IC: {measured:.2} vs {geometry:.2}");
    }

    #[test]
    fn idles_without_creeping() {
        let mut car = new_car();
        let mut out = CarOutput::default();
        for _ in 0..3000 {
            out = car.step(&Controls::default(), 1e-3);
        }
        assert!((out.drivetrain.rpm - 1000.0).abs() < 100.0, "idle {} rpm", out.drivetrain.rpm);
        assert!(car.velocity.length() < 0.05, "creeping at {:?}", car.velocity);
    }

    #[test]
    fn zero_to_100_kmh_is_plausible_and_respects_the_limiter() {
        let mut car = new_car();
        let (t, max_rpm) = launch(&mut car, 100.0 / 3.6, 6500.0, 20.0);
        let t = t.expect("must reach 100 km/h");
        // Formula Ford 1600: roughly 5-7 s, traction-limited off the line.
        assert!((4.5..9.0).contains(&t), "0-100 km/h in {t:.2} s");
        assert!(max_rpm < 6800.0 + 150.0, "limiter overshoot to {max_rpm:.0} rpm");
    }

    #[test]
    fn top_speed_is_limiter_or_drag_bound() {
        let mut car = new_car();
        launch(&mut car, f64::INFINITY, 6600.0, 60.0);
        let kmh = car.body_velocity().x * 3.6;
        assert_eq!(car.drivetrain().gear(), 4);
        assert!((165.0..200.0).contains(&kmh), "top speed {kmh:.0} km/h");
    }

    #[test]
    fn clutch_locks_when_cruising() {
        let mut car = new_car();
        car.set_speed(25.0);
        let out = drive(&mut car, 25.0, 0.0, 3.0, 1e-3);
        assert!(out.drivetrain.clutch_slip_rpm.abs() < 5.0, "slip {} rpm", out.drivetrain.clutch_slip_rpm);
        assert!(out.drivetrain.gear >= 3);
    }

    #[test]
    fn engine_braking_slows_the_car() {
        let coast = |clutch| {
            let mut car = new_car();
            car.set_speed(25.0);
            for _ in 0..2000 {
                car.step(&Controls { clutch, ..Default::default() }, 1e-3);
            }
            car.body_velocity().x
        };
        let in_gear = coast(None);
        let declutched = coast(Some(1.0));
        assert!(in_gear < declutched - 0.3, "in gear {in_gear} vs clutch in {declutched}");
    }

    #[test]
    fn reverses_from_rest_through_neutral() {
        let mut car = new_car();
        for i in 0..4000 {
            if i < 500 {
                car.shift_down(); // 1 -> N -> R (held: one shift at a time)
            }
            let throttle = if i > 500 { 0.3 } else { 0.0 };
            car.step(&Controls { throttle, ..Default::default() }, 1e-3);
        }
        assert_eq!(car.drivetrain().gear(), crate::drivetrain::REVERSE);
        assert!(car.body_velocity().x < -2.0, "reversing at {} m/s", car.body_velocity().x);
    }

    /// Part throttle in second at 17 m/s, then floored: shaft torque trace
    /// (without the firing pulses).
    fn tip_in(dt: f64) -> Vec<f64> {
        // The mean torque only: the firing pulses' ripple would hide the shunt.
        let mut car = car_with(|p| p.engine.compression.as_mut().unwrap().firing_pulses = false);
        car.set_speed(17.0);
        assert_eq!(car.drivetrain().gear(), 2);
        let mut shaft = Vec::new();
        for i in 0..(4.0 / dt) as usize {
            let t = i as f64 * dt;
            let throttle = if t < 3.0 { (0.5 * (17.0 - car.body_velocity().x)).clamp(0.0, 0.3) } else { 1.0 };
            let out = car.step(&Controls { throttle, ..Default::default() }, dt);
            if t >= 3.0 {
                shaft.push(out.drivetrain.shaft_torque);
            }
        }
        shaft
    }

    #[test]
    fn tip_in_shunts_then_the_tires_damp_it() {
        let dt = 1e-3;
        let shaft = tip_in(dt);
        let settled = shaft[400..600].iter().sum::<f64>() / 200.0;
        let peaks: Vec<usize> = (1..600).filter(|&i| shaft[i] > shaft[i - 1] && shaft[i] >= shaft[i + 1]).collect();
        let freq = 1.0 / ((peaks[1] - peaks[0]) as f64 * dt);
        let overshoot = shaft[peaks[0]] / settled - 1.0;
        // Below the rigid-wheel estimate (7.9 Hz): the tires are compliant too.
        assert!((5.5..7.9).contains(&freq), "shunt {freq:.1} Hz");
        assert!((0.1..0.5).contains(&overshoot), "overshoot {overshoot:.2}");
        let late = shaft[300..600].iter().map(|&x| (x - settled).abs()).fold(0.0, f64::max);
        assert!(late < 0.05 * settled, "still ringing {late:.0} N m about {settled:.0}");
        // Same first peak at 360 Hz.
        let coarse = tip_in(1.0 / 360.0);
        let peak = |s: &[f64]| s.iter().copied().fold(f64::MIN, f64::max);
        assert!((peak(&coarse) / peak(&shaft) - 1.0).abs() < 0.05, "{} vs {}", peak(&coarse), peak(&shaft));
    }

    #[test]
    fn h_pattern_pulls_away_on_the_clutch_pedal() {
        let mut car = new_car();
        car.set_lever(Some(1));
        let mut min_rpm = f64::MAX;
        let mut pedal: f64 = 1.0;
        for i in 0..4000 {
            let t = f64::from(i) * 1e-3;
            let rpm = car.drivetrain().rpm();
            // Let the pedal out over ~1.5 s, pausing in the bite (pushing
            // back in) whenever the revs sag, as a driver does.
            if t >= 0.5 {
                pedal = (pedal - 1e-3 / 1.5 + if rpm < 2200.0 { 2e-3 } else { 0.0 }).clamp(0.0, 1.0);
            }
            let throttle = (0.002 * (3000.0 - rpm)).clamp(0.0, 1.0);
            let out = car.step(&Controls { throttle, clutch: Some(pedal), ..Default::default() }, 1e-3);
            if t > 0.5 {
                min_rpm = min_rpm.min(out.drivetrain.rpm);
            }
        }
        assert!(min_rpm > 1500.0, "bogged to {min_rpm:.0} rpm");
        assert!(car.body_velocity().x > 5.0, "only {} m/s", car.body_velocity().x);
        assert_eq!(car.drivetrain().gear(), 1);
    }

    #[test]
    fn braking_to_a_stop_in_gear_stalls_instead_of_creeping() {
        // Clutch pedal never pressed: the engine stalls as the car stops and
        // must not push it along (no restart pulses through the clutch).
        for dt in [1e-3, 1.0 / 360.0] {
            let mut car = new_car();
            car.set_lever(Some(2));
            car.set_speed(17.0);
            let mut out = CarOutput::default();
            for _ in 0..(6.0 / dt) as usize {
                out = car.step(&Controls { brake: 1.0, clutch: Some(0.0), ..Default::default() }, dt);
            }
            assert!(out.drivetrain.stalled, "dt {dt}: {:?}", out.drivetrain);
            assert!(car.body_velocity().x.abs() < 0.05, "dt {dt}: creeping at {} m/s", car.body_velocity().x);
            assert!(out.drivetrain.shaft_torque.abs() < 50.0, "dt {dt}: shaft {}", out.drivetrain.shaft_torque);
        }
    }

    #[test]
    fn downshift_does_not_lock_the_rears() {
        let mut car = new_car();
        car.set_speed(25.0);
        car.step(&Controls::default(), 1e-3);
        car.shift_down();
        let mut worst: f64 = 0.0;
        for _ in 0..800 {
            let out = car.step(&Controls::default(), 1e-3);
            worst = worst.min(out.corners[RL].wheel.slip_ratio).min(out.corners[RR].wheel.slip_ratio);
        }
        assert!(worst > -0.15, "rear slip ratio reached {worst}");
    }

    #[test]
    fn acceleration_transfers_load_rearward() {
        let mut car = new_car();
        let mut out = CarOutput::default();
        for _ in 0..1500 {
            out = car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
        }
        let p = &car.definition().params;
        let f = fz(&out);
        let static_rear = weight(&car) * (1.0 - p.mass.weight_front);
        let transfer = f[RL] + f[RR] - static_rear;
        let expected = p.mass.mass * out.acceleration.x * p.mass.cg_height / p.geometry.wheelbase;
        assert!(out.acceleration.x > 3.0, "accel {}", out.acceleration.x);
        assert!((transfer / expected - 1.0).abs() < 0.05, "transfer {transfer} N vs {expected} N");
    }

    #[test]
    fn braking_transfers_load_forward() {
        let mut car = new_car();
        car.set_speed(25.0);
        let mut out = CarOutput::default();
        for _ in 0..1000 {
            out = car.step(&Controls { brake: 0.5, ..Default::default() }, 1e-3);
        }
        let p = &car.definition().params;
        let f = fz(&out);
        let static_front = weight(&car) * p.mass.weight_front;
        let transfer = f[FL] + f[FR] - static_front;
        let expected = -p.mass.mass * out.acceleration.x * p.mass.cg_height / p.geometry.wheelbase;
        assert!(out.acceleration.x < -5.0, "decel {}", out.acceleration.x);
        assert!((transfer / expected - 1.0).abs() < 0.05, "transfer {transfer} N vs {expected} N");
    }

    /// Compliance steer (APE-237): in a steady left turn the outside front
    /// tire is pushed inboard and toes out (steers right) by the file's
    /// rate times its lateral force, and the car turns less sharply.
    /// Without compliance nothing changes.
    #[test]
    fn compliance_toes_the_outside_front_out() {
        let rigid = |p: &mut crate::CarParams| (p.front.compliance, p.rear.compliance) = (None, None);
        let soft = Compliance { lateral_toe_deg_per_kn: 0.2, ..Compliance::default() };
        let sw = 8.0 * 2.0_f64.to_radians();
        let run = |car: &mut Car| {
            car.set_speed(20.0);
            drive(car, 20.0, sw, 6.0, 1e-3)
        };
        let (mut a, mut b) = (car_with(rigid), car_with(|p| {
            rigid(p);
            p.front.compliance = Some(soft);
        }));
        let (oa, ob) = (run(&mut a), run(&mut b));
        let fy = ob.corners[FR].wheel.forces.fy;
        let expected = 0.2 * fy * 1e-3;
        let toe = (oa.corners[FR].steer_angle - ob.corners[FR].steer_angle).to_degrees();
        println!("outside front at {:.2} kN: toe-out {toe:.4} deg (expected {expected:.4}); yaw rate {:.3} -> {:.3} rad/s", fy * 1e-3, a.angular_velocity.z, b.angular_velocity.z);
        assert!(fy > 500.0 && (toe / expected - 1.0).abs() < 0.1, "{toe} vs {expected}");
        assert!(b.angular_velocity.z < a.angular_velocity.z);
        // A zero compliance table is the rigid car, bit for bit.
        let mut c = car_with(|p| {
            rigid(p);
            p.front.compliance = Some(Compliance::default());
        });
        let oc = run(&mut c);
        assert_eq!(oc.corners[FR].steer_angle, oa.corners[FR].steer_angle);
        assert_eq!(c.position, a.position);
    }

    /// Parked with road-car compliance (0.3 deg/kN of toe, 0.2 braking,
    /// both axles) the wheels do not chatter against the tires' sticky
    /// bristles at any step size: the forces and the toe settle near 0.
    #[test]
    fn compliance_rests_quietly_at_a_standstill() {
        let road = Compliance { lateral_toe_deg_per_kn: 0.3, braking_toe_deg_per_kn: 0.2, lateral_camber_deg_per_kn: 0.2 };
        for dt in [1e-4, 1e-3, 1.0 / 360.0] {
            let mut car = car_with(|p| (p.front.compliance, p.rear.compliance) = (Some(road), Some(road)));
            let mut out = CarOutput::default();
            for _ in 0..(1.0 / dt) as usize {
                out = car.step(&Controls::default(), dt);
            }
            let force = out.corners.iter().map(|c| c.wheel.forces.fx.hypot(c.wheel.forces.fy)).fold(0.0, f64::max);
            let toe = out.corners.iter().map(|c| c.steer_angle.abs()).fold(0.0, f64::max).to_degrees();
            println!("parked at {:.0} Hz: largest tire force {force:.1} N, toe {toe:.5} deg", 1.0 / dt);
            assert!(force < 50.0 && toe < 0.01, "{force} N, {toe} deg");
        }
    }

    /// The steering yields to the kingpin moments (APE-252): in a steady
    /// left turn both wheels' aligning moments push the rack right, it
    /// shifts by the shared compliance times their sum plus each tie rod's
    /// by its own, the road wheels steer less than the rim asks and the car
    /// turns less sharply. The column still feels the moments' virtual
    /// work (`column_torque_is_the_virtual_work_of_the_kingpin_moments`).
    /// Without `[steering.stiffness]`, or with an empty one, nothing moves.
    #[test]
    fn steering_yields_to_the_kingpin_moments() {
        let sw = 8.0 * 2.0_f64.to_radians();
        let run = |car: &mut Car| {
            car.set_speed(20.0);
            drive(car, 20.0, sw, 6.0, 1e-3)
        };
        let mut rigid = car_with(|p| p.steering.stiffness = None);
        let mut soft = new_car();
        let k = soft.definition().params.steering.stiffness.expect("the FF1600 gives one");
        let (or, os) = (run(&mut rigid), run(&mut soft));
        let r = soft.rack().unwrap().clone();
        let (shared, rod) = k.compliance(r.per_rad);
        let force = [FL, FR].map(|i| os.corners[i].kingpin_moment * os.corners[i].kingpin_gear / r.per_rad);
        for (j, i) in [FL, FR].into_iter().enumerate() {
            let expected = shared * (force[0] + force[1]) + rod * force[j];
            let y = os.corners[i].rack_yield;
            println!("{i}: rack yield {:.4} mm (expected {:.4}), steer {:.4} -> {:.4} deg", y * 1e3, expected * 1e3, or.corners[i].steer_angle.to_degrees(), os.corners[i].steer_angle.to_degrees());
            assert!(y < -5e-5 && (y / expected - 1.0).abs() < 0.01, "{y} vs {expected}");
            assert!(os.corners[i].steer_angle < or.corners[i].steer_angle);
            assert_eq!(or.corners[i].rack_yield, 0.0);
        }
        println!("yaw rate {:.4} -> {:.4} rad/s, column {:.3} -> {:.3} N m", rigid.angular_velocity.z, soft.angular_velocity.z, or.steering_torque, os.steering_torque);
        assert!(soft.angular_velocity.z < rigid.angular_velocity.z);
        assert!(os.steering_torque < 0.0 && os.steering_torque > or.steering_torque);
        // An empty table is the rigid car, bit for bit.
        let mut empty = car_with(|p| p.steering.stiffness = Some(SteeringStiffness::default()));
        let oe = run(&mut empty);
        assert_eq!(oe.corners[FL].steer_angle, or.corners[FL].steer_angle);
        assert_eq!(empty.position, rigid.position);
    }

    /// Braking straight, the two kingpin moments about the scrub radius
    /// cancel at the rack, so the column and the rack's mounts do not
    /// give; each tie rod still stretches under its own wheel's, and both
    /// wheels toe out (APE-252).
    #[test]
    fn braking_stretches_the_tie_rods_alone() {
        let mut car = new_car();
        car.set_speed(25.0);
        let mut out = CarOutput::default();
        for _ in 0..500 {
            out = car.step(&Controls { brake: 0.6, ..Controls::default() }, 1e-3);
        }
        let k = car.definition().params.steering.stiffness.unwrap();
        let r = car.rack().unwrap().clone();
        let (shared, rod) = k.compliance(r.per_rad);
        let [l, rr] = [FL, FR].map(|i| out.corners[i].rack_yield);
        let force = [FL, FR].map(|i| out.corners[i].kingpin_moment * out.corners[i].kingpin_gear / r.per_rad);
        println!("braking: rack yield {:.4} / {:.4} mm, forces {force:?} N, steer {:.4} / {:.4} deg", l * 1e3, rr * 1e3, out.corners[FL].steer_angle.to_degrees(), out.corners[FR].steer_angle.to_degrees());
        assert!(((l + rr) * 0.5).abs() < 0.05 * l.abs(), "{l} {rr}");
        assert!((l / (rod * force[0] + shared * (force[0] + force[1])) - 1.0).abs() < 0.05);
        // Toe-out: the left wheel steers left (+), the right right.
        assert!(out.corners[FL].steer_angle > 1e-4 && out.corners[FR].steer_angle < -1e-4);
    }

    /// Parked with the wheel turned and the steering three times as soft
    /// as the FF1600's (2.4 N m/deg at the rim at 8:1, 150 N m per degree
    /// at the road wheel: about a road car's with power steering), the
    /// yield settles against the tires' sticky bristles at any step size:
    /// no chatter in the column torque. The compliance's 5 ms lag is what
    /// holds it; five times as soft chatters at 360 Hz.
    #[test]
    fn steering_yield_rests_quietly_at_a_standstill() {
        let soft = SteeringStiffness { column: Some(700.0 / 3.0), rack: Some(1e7 / 3.0), tie_rod: Some(1.5e7 / 3.0) };
        for dt in [1e-4, 1e-3, 1.0 / 360.0] {
            let mut car = car_with(|p| p.steering.stiffness = Some(soft));
            let c = Controls { steering_wheel_angle: 1.0, ..Controls::default() };
            let n = (1.0 / dt) as usize;
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            for s in 0..2 * n {
                let out = car.step(&c, dt);
                if s >= 2 * n - n / 5 {
                    (lo, hi) = (lo.min(out.steering_torque), hi.max(out.steering_torque));
                }
            }
            println!("parked at {:.0} Hz, wheel at 57 deg: column {lo:.4} .. {hi:.4} N m", 1.0 / dt);
            assert!(hi - lo < 0.02, "{lo} .. {hi}");
            assert!(car.velocity.length() < 1e-4, "{:?}", car.velocity);
        }
    }

    /// `[steering.stiffness]` yields along the rack, so a car without one
    /// is refused at load; a stiffness must be positive.
    #[test]
    fn steering_stiffness_needs_a_rack() {
        let def = new_car().definition().clone();
        assert!(def.check_rack().is_ok());
        let mut no_rack = def.clone();
        no_rack.params.steering.rack_travel_per_rev = None;
        assert!(no_rack.check_rack().unwrap_err().contains("needs rack_travel_per_rev"));
        let mut negative = def.clone();
        negative.params.steering.stiffness = Some(SteeringStiffness { rack: Some(-1.0), ..SteeringStiffness::default() });
        assert!(negative.check_rack().is_err());
    }

    #[test]
    fn steady_cornering_transfers_load_outward() {
        let mut car = new_car();
        car.set_speed(20.0);
        let sw = 8.0 * 2.0_f64.to_radians(); // 2 deg at the road wheels, left
        let out = drive(&mut car, 20.0, sw, 8.0, 1e-3);
        let p = &car.definition().params;
        let ay = out.acceleration.y;
        assert!(ay > 2.0 && car.angular_velocity.z > 0.0, "ay {ay}, r {}", car.angular_velocity.z);

        let f = fz(&out);
        let outer_minus_inner = (f[FR] + f[RR]) - (f[FL] + f[RL]);
        let track = 0.5 * (p.geometry.track_front + p.geometry.track_rear);
        let expected = 2.0 * p.mass.mass * ay * p.mass.cg_height / track;
        assert!((outer_minus_inner / expected - 1.0).abs() < 0.05, "{outer_minus_inner} N vs {expected} N");
    }

    /// Left-hand steady cornering at 20 m/s.
    fn corner_steadily(car: &mut Car) -> CarOutput {
        car.set_speed(20.0);
        drive(car, 20.0, 8.0 * 2.0_f64.to_radians(), 8.0, 1e-3)
    }

    #[test]
    fn geometric_load_transfer_matches_the_roll_centres() {
        // What the springs do not carry of each axle's lateral load transfer
        // goes through the links: the lateral force that reaches the body
        // (tire force less what accelerates the unsprung masses) x roll-
        // centre height / (t/2), split over two wheels. Gently (~0.25 g):
        // body roll tilts the force lines (the roll centres move), which this
        // linear check leaves out.
        let mut car = new_car();
        car.set_speed(20.0);
        let out = drive(&mut car, 20.0, 8.0 * 0.75_f64.to_radians(), 8.0, 1e-3);
        let p = &car.definition().params;
        for (axle, l, r, track) in [(&p.front, FL, FR, p.geometry.track_front), (&p.rear, RL, RR, p.geometry.track_rear)] {
            let c = &out.corners;
            let transfer = c[r].fz - c[l].fz;
            let elastic = c[r].suspension_force - c[l].suspension_force;
            let fy = c[l].wheel.forces.fy + c[r].wheel.forces.fy - 2.0 * axle.unsprung_mass * out.acceleration.y;
            let rc = (transfer - elastic) * 0.5 * track / fy;
            assert!((rc / axle.roll_centre_height - 1.0).abs() < 0.05, "roll centre {rc:.4} m vs {}", axle.roll_centre_height);
        }
    }

    #[test]
    fn roll_centres_at_cg_height_stop_suspension_roll() {
        let roll = |car: &mut Car| {
            let out = corner_steadily(car);
            assert!(out.acceleration.y > 2.0);
            (out.corners[FR].travel - out.corners[FL].travel, out.corners[RR].travel - out.corners[RL].travel)
        };
        let base = roll(&mut new_car());
        let high = roll(&mut car_with(|p| {
            // The links carry M ay h when rc x (lateral force on the body)
            // equals it; the unsprung masses' own inertia does not reach the
            // body, so the roll centres sit a little above the CG.
            let m = &p.mass;
            let rc = m.cg_height * m.mass / (m.mass - 2.0 * (p.front.unsprung_mass + p.rear.unsprung_mass));
            p.front.roll_centre_height = rc;
            p.rear.roll_centre_height = rc;
        }));
        assert!(base.0 > 0.004, "baseline front roll travel {}", base.0);
        // Not exactly zero: the tires deflect and the body rolls on them,
        // which moves the roll centres a little.
        assert!(high.0.abs() < 0.1 * base.0 && high.1.abs() < 0.1 * base.1, "{high:?} vs {base:?}");
    }

    #[test]
    fn body_roll_and_camber_gain_reach_the_tire() {
        let mut car = new_car();
        let out = corner_steadily(&mut car);
        let roll = car.orientation.rotate(Vec3::Y).z.asin(); // left side up in a left turn
        assert!(roll > 0.002, "roll {roll}");
        for i in 0..4 {
            let c = &car.corners[i];
            // ISO inclination relative to the ground: body camber, less roll.
            // Fronts: plus the camber from turning about the tilted kingpin
            // (where the travel has carried it).
            let pose = c.kinematics.pose(out.corners[i].travel);
            let travel_camber = c.camber + pose.camber;
            let steer_camber = c.axis.map_or(0.0, |k| k.steer(k.solve(out.corners[i].steer_angle).0).camber - travel_camber);
            if i < RL {
                // Caster leans both fronts into the (left) turn.
                assert!(steer_camber > 0.0, "corner {i}: {steer_camber}");
            }
            let expected = travel_camber + steer_camber - roll;
            assert!((out.corners[i].camber - expected).abs() < 0.05_f64.to_radians(), "corner {i}");
        }
        // The outer front leans out less than the body rolls: camber gain.
        assert!(car.corners[FR].kinematics.pose(out.corners[FR].travel).camber > 0.0);
    }

    #[test]
    fn full_anti_dive_and_anti_lift_hold_the_pitch_in_braking() {
        // Clutch in: engine braking would come through the half-shafts,
        // which react at the wheel centre (anti-squat geometry).
        let brake = |car: &mut Car| {
            car.set_speed(25.0);
            let mut out = CarOutput::default();
            for _ in 0..1000 {
                out = car.step(&Controls { brake: 0.5, clutch: Some(1.0), ..Default::default() }, 1e-3);
            }
            assert!(out.acceleration.x < -5.0);
            (out.corners[FL].travel, out.corners[RL].travel)
        };
        let base = brake(&mut new_car());
        let full = brake(&mut car_with(|p| {
            // Links carry each axle's whole share of M ax h / L when the
            // side-view force line slope x (brake force less the unsprung
            // masses' inertia) equals it.
            let m = &p.mass;
            let k = m.mass * m.cg_height / p.geometry.wheelbase;
            let bias = p.brakes.front_bias();
            p.front.sv_ic_height = p.front.sv_swing_arm_length * k / (bias * m.mass - 2.0 * p.front.unsprung_mass);
            p.rear.sv_ic_height = p.rear.sv_swing_arm_length * k / ((1.0 - bias) * m.mass - 2.0 * p.rear.unsprung_mass);
        }));
        assert!(base.0 > 0.003 && base.1 < -0.003, "baseline travel {base:?}");
        assert!(full.0.abs() < 0.1 * base.0 && full.1.abs() < -0.1 * base.1, "{full:?} vs {base:?}");
    }

    #[test]
    fn full_anti_squat_holds_the_rear_up() {
        let squat = |car: &mut Car| {
            let mut out = CarOutput::default();
            for _ in 0..1500 {
                out = car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
            }
            assert!(out.acceleration.x > 3.0);
            out.corners[RL].travel
        };
        let base = squat(&mut new_car());
        let full = squat(&mut car_with(|p| {
            // Drive force F at the wheel centre (radius R): the links carry
            // ((F - m_u ax) h_ic - F R) / l per wheel; all of M ax h / L when
            // h_ic = M (R + h l / L) / (M - 2 m_u).
            let radius = 0.271; // rear loaded radius at static load: 0.2794 - 1470 N / 180 kN/m
            let m = &p.mass;
            let l = p.rear.sv_swing_arm_length;
            p.rear.sv_ic_height = m.mass * (radius + m.cg_height * l / p.geometry.wheelbase)
                / (m.mass - 2.0 * p.rear.unsprung_mass);
        }));
        assert!(base > 0.002, "baseline squat {base}");
        assert!(full.abs() < 0.1 * base, "{full} vs {base}");
    }

    #[test]
    fn wheel_hops_at_its_natural_frequency() {
        // Kick a rear wheel (no anti-roll bar) upward and time its bounce.
        let mut car = new_car();
        for _ in 0..1000 {
            car.step(&Controls::default(), 1e-4);
        }
        // Time the sign changes of the travel *rate*: the body's own slow
        // heave and roll (~3 Hz, larger on a wide track with a light body)
        // shift the travel itself, but weigh ~5x less in its rate. This
        // mode is damped hard (zeta ~0.65), so it crosses only a few times.
        car.corners[RL].travel_rate = 0.3;
        let mut crossings = Vec::new();
        let mut last = car.corners[RL].travel_rate;
        for n in 0..3000 {
            car.step(&Controls::default(), 1e-4);
            let x = car.corners[RL].travel_rate;
            if last > 0.0 && x <= 0.0 || last < 0.0 && x >= 0.0 {
                crossings.push(f64::from(n) * 1e-4);
            }
            last = x;
        }
        let c = car.corners[RL];
        let omega = ((c.wheel_rate + c.tire_rate) / c.unsprung_mass).sqrt();
        let zeta = 0.5 * (c.bump + c.rebound) / (2.0 * (c.unsprung_mass * (c.wheel_rate + c.tire_rate)).sqrt());
        let expected = omega * (1.0 - zeta * zeta).sqrt() / std::f64::consts::TAU;
        let measured = 1.0 / (crossings[2] - crossings[0]);
        assert!((measured / expected - 1.0).abs() < 0.05, "hop at {measured:.1} Hz, expected ~{expected:.1} Hz");
    }

    #[test]
    fn steering_torque_centres_the_wheel() {
        let mut car = new_car();
        car.set_speed(20.0);
        let out = drive(&mut car, 20.0, 8.0 * 2.0_f64.to_radians(), 3.0, 1e-3);
        assert!(out.steering_torque < -1.0 && out.steering_torque > -40.0, "torque {}", out.steering_torque);
        let out = drive(&mut car, 20.0, -8.0 * 2.0_f64.to_radians(), 3.0, 1e-3);
        assert!(out.steering_torque > 1.0, "torque {}", out.steering_torque);
    }

    #[test]
    fn starting_with_the_wheel_turned_does_not_kick() {
        let mut car = new_car();
        let out = car.step(&Controls { steering_wheel_angle: 0.5, ..Default::default() }, 1e-3);
        assert!(out.steering_torque.abs() < 0.5, "first-step torque {}", out.steering_torque);
    }

    #[test]
    fn ackermann_turns_the_inner_wheel_more() {
        let car = new_car();
        let [l, r, _, _] = car.steer_angles(0.5);
        assert!(l > r && r > 0.0, "left {l} right {r}");
        let [l, r, _, _] = car.steer_angles(-0.5);
        assert!(r < l && l < 0.0, "left {l} right {r}");
    }

    /// Steering through the rack (APE-223): the car files' ratio and
    /// Ackermann are the rack's, checked at load; a file that disagrees
    /// is refused with what the hardpoints give. Without rack data (or
    /// with the hardpoints dropped for a comparison run) the wheels steer
    /// by `ratio` and `ackermann` as before.
    #[test]
    fn rack_gives_the_files_ratio_and_ackermann() {
        for car in [new_car(), av21()] {
            let def = car.definition().clone();
            let s = &def.params.steering;
            let (ratio, ackermann) = def.rack_values().expect("a rack");
            assert!((ratio / s.ratio - 1.0).abs() < 0.01 && (ackermann - s.ackermann).abs() < 0.02, "{ratio} {ackermann}");
            // Through the rack the inner wheel turns more, increasingly
            // so towards the lock.
            let [(l, _), (r, _)] = def.rack_steer(0.5 * car.rack().unwrap().lock).unwrap();
            assert!(l > r && r > 0.0, "{l} {r}");
            let mut wrong = def.clone();
            wrong.params.steering.ratio *= 1.05;
            let e = wrong.check_rack().unwrap_err();
            assert!(e.contains(&format!("ratio = {ratio:.3}")), "{e}");
            let mut wrong = def.clone();
            wrong.params.steering.ackermann += 0.1;
            assert!(wrong.check_rack().is_err());

            // No rack data: ratio and Ackermann, the gear exactly 1 / ratio.
            let mut fixed = def.clone();
            fixed.params.steering.rack_travel_per_rev = None;
            let fixed = Car::new(fixed);
            assert!(fixed.rack().is_none());
            for (angle, rate) in fixed.front_steer(0.0) {
                assert!(angle == 0.0 && (rate * s.ratio - 1.0).abs() < 1e-12);
            }
            // Linear suspension (no tie rod): no rack to steer through.
            let mut linear = def.clone();
            linear.params.front.make_linear();
            assert!(linear.rack().is_none() && linear.check_rack().is_err());
        }
    }

    #[test]
    fn steering_gear_rates_are_the_angle_derivatives() {
        let car = new_car();
        let ratio = car.definition().params.steering.ratio;
        // Through the rack the gear on centre is the hardpoints' (the
        // loader holds it within 1 % of `ratio`).
        assert!(car.rack().is_some());
        for (i, rate) in car.front_steer(0.0).iter().map(|s| s.1).enumerate() {
            assert!((rate * ratio - 1.0).abs() < 0.01, "wheel {i}: {rate}");
        }
        for sw in [-3.0, -1.0, -0.2, 0.1, 0.7, 2.5] {
            let h = 1e-6;
            let (lo, hi) = (car.front_steer(sw - h), car.front_steer(sw + h));
            for (i, s) in car.front_steer(sw).iter().enumerate() {
                let fd = (hi[i].0 - lo[i].0) / (2.0 * h);
                assert!((s.1 - fd).abs() < 1e-6, "sw {sw} wheel {i}: {} vs {fd}", s.1);
            }
        }
        // Past the lock the angles stop and the gear holds its at-lock value.
        let lock = car.definition().params.steering.max_wheel_angle_deg.to_radians() * ratio;
        assert_eq!(car.front_steer(lock + 0.5)[0].0, car.front_steer(lock)[0].0);
        assert_eq!(car.front_steer(lock + 0.5)[1].1, car.front_steer(lock)[1].1);
    }

    /// A progressive rack (APE-274) on the FF1600, quickening from 8:1 on
    /// centre to 6:1 at 120 deg of rim.
    fn progressive_ff1600(p: &mut crate::CarParams) {
        p.steering.progressive = Some(crate::steering::ProgressiveRack { steering_wheel_deg: vec![0.0, 20.0, 120.0], ratio: vec![8.0, 8.0, 6.0] });
    }

    /// A progressive rack, through the rack and by `ratio` (APE-274): the
    /// same on centre, the loader's checks still hold (the on-centre ratio,
    /// and the Ackermann at the same rack travel to the stops, so at the
    /// same road-wheel lock), the lock comes sooner at the rim with the
    /// gear quicker there by the pitch, and each wheel's gear is its
    /// angle's derivative everywhere.
    #[test]
    fn progressive_rack_quickens_towards_the_lock() {
        for through_rack in [true, false] {
            let without = |p: &mut crate::CarParams| {
                if !through_rack {
                    p.steering.rack_travel_per_rev = None;
                    p.steering.stiffness = None;
                }
            };
            let plain = car_with(without);
            let car = car_with(|p| {
                without(p);
                progressive_ff1600(p);
            });
            assert_eq!(car.rack().is_some(), through_rack);
            let (def, s) = (car.definition(), &car.definition().params.steering);
            def.check_rack().expect("the rack gives the file's ratio and Ackermann");
            if through_rack {
                let ((r, a), (r0, a0)) = (def.rack_values().unwrap(), plain.definition().rack_values().unwrap());
                assert!((r - r0).abs() < 1e-12 && (a - a0).abs() < 1e-9, "{r} {a} vs {r0} {a0}");
                assert_eq!(car.rack().unwrap().lock, s.lock());
            }
            let (lock, plain_lock) = (s.lock(), plain.definition().params.steering.lock());
            // 20 deg at 8:1, 100 at the mean of the pitches (8/7 of the
            // centre's), the rest at 4/3: 240 deg x 8 / 8 of travel to 25 deg.
            let expected = 20.0 + 100.0 + (8.0 * 25.0 - 20.0 - 100.0 * 7.0 / 6.0) * 0.75;
            assert!((lock.to_degrees() - expected).abs() < 1e-9 && plain_lock.to_degrees() == 200.0, "{} {}", lock.to_degrees(), plain_lock.to_degrees());
            assert_eq!(car.front_steer(0.0), plain.front_steer(0.0));
            let (at, plain_at) = (car.front_steer(lock), plain.front_steer(plain_lock));
            for i in 0..2 {
                assert!((at[i].0 - plain_at[i].0).abs() < 1e-9, "wheel {i}: {} vs {}", at[i].0, plain_at[i].0);
                assert!((at[i].1 / plain_at[i].1 - 4.0 / 3.0).abs() < 1e-6, "wheel {i}: gear {} vs {}", at[i].1, plain_at[i].1);
            }
            for sw in [-2.8, -1.0, -0.2, 0.1, 0.34, 0.36, 0.7, 2.0, 2.5] {
                let h = 1e-6;
                let (lo, hi) = (car.front_steer(sw - h), car.front_steer(sw + h));
                for (i, st) in car.front_steer(sw).iter().enumerate() {
                    let fd = (hi[i].0 - lo[i].0) / (2.0 * h);
                    assert!((st.1 - fd).abs() < 1e-6, "rack {through_rack}, sw {sw} wheel {i}: {} vs {fd}", st.1);
                }
            }
            assert_eq!(car.front_steer(lock + 0.5)[0].0, at[0].0);
            assert_eq!(car.front_steer(lock + 0.5)[1].1, at[1].1);
        }
    }

    /// The column torque is the virtual work of the two kingpin moments:
    /// sum of M_i d(kingpin angle_i)/d(steering-wheel angle), here with the
    /// gear found by finite differences through Ackermann and the axis tilt.
    #[test]
    fn column_torque_is_the_virtual_work_of_the_kingpin_moments() {
        for assist in [None, Some(crate::steering::tests::test_assist())] {
            let mut car = car_with(|p| p.steering.assist = assist.clone());
            rack_torque_is_the_virtual_work(&mut car);
            // Through a progressive rack (APE-274), 0.8 rad past its
            // straight-ahead zone: the gear at the present angle.
            let mut car = car_with(|p| {
                p.steering.assist = assist.clone();
                progressive_ff1600(p);
            });
            rack_torque_is_the_virtual_work(&mut car);
        }
    }

    /// The rack's torque against the kingpin moments' virtual work; with
    /// power steering the rim carries the rack's less the assist, which
    /// settles on the boost curve's split (APE-265).
    fn rack_torque_is_the_virtual_work(car: &mut Car) {
        let sw = 0.8;
        let out = drive(car, 15.0, sw, 3.0, 1e-3);
        let h = 1e-6;
        let mut expected = 0.0;
        let rack = car.rack().expect("steered through the rack").clone();
        for i in [FL, FR] {
            let k = *car.kingpin(i).expect("front kingpin");
            // The steer at the step's travel: the rack's and the bump steer,
            // and the compliance steer (APE-237), which the rack does not
            // move. The steering's own yield (APE-252) shifts the rack
            // the tie rod pulls from; the gear is taken there.
            let kin = car.corners[i].kinematics;
            let at = |sw: f64| kin.pose_with_rack(out.corners[i].travel, rack.position(sw) + out.corners[i].rack_yield).steer;
            let toe = out.corners[i].steer_angle - at(sw);
            let delta = |sw: f64| k.solve(at(sw) + toe).0;
            expected += out.corners[i].kingpin_moment * (delta(sw + h) - delta(sw - h)) / (2.0 * h);
        }
        assert!(out.rack_torque.abs() > 1.0 && out.corners[FL].rack_yield != 0.0);
        assert!((out.rack_torque - expected).abs() < 1e-6, "{} vs {expected}", out.rack_torque);
        assert_eq!(out.steering_torque, out.rack_torque - out.assist_torque);
        match &car.definition().params.steering.assist {
            None => assert_eq!(out.assist_torque, 0.0),
            Some(a) => {
                let split = a.split(out.rack_torque, car.body_velocity().x);
                assert!(split.abs() > 1.0 && (out.assist_torque - split).abs() < 0.01 * split.abs(), "{} vs {split}", out.assist_torque);
            }
        }
    }

    /// Outside moments on the front uprights, a contact's kick in `drive`
    /// (APE-275, APE-277), step in with the tires': the rack's torque
    /// gains their torque at the rim through each wheel's gear, held to the
    /// cap, and the steering's compliance yields to them in the same step.
    /// Without power steering the rim gets the rack's torque. With it the
    /// rim never carries more than the rack's (the unassisted value, kick
    /// included) nor torque against it, at any kick, sign or rate; a held
    /// kick settles on the boost curve's split. No kick leaves the step
    /// bit for bit as without.
    #[test]
    fn an_outside_rack_torque_is_assisted_within_the_rack() {
        // About the kingpins [N m]; through a ~1/8 gear 400 N m is ~50 N m
        // at the rim, well past the cap.
        let kicks = [[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [-60.0, 0.0], [0.0, 25.0], [-4.0, -4.0], [0.0, 0.0], [400.0, 300.0], [-400.0, 0.0], [8e-3, 0.0]];
        const CAP: f64 = 8.0;
        for dt in [1e-3, 1.0 / 360.0] {
            for assist in [None, Some(crate::steering::tests::test_assist())] {
                let mut car = car_with(|p| p.steering.assist = assist.clone());
                assert!(car.steer_compliance.is_some());
                drive(&mut car, 15.0, 0.8, 2.0, dt);
                let c = Controls { steering_wheel_angle: 0.8, ..Controls::default() };
                let (mut kicked, mut capped) = (0, 0);
                for s in 0..2000 {
                    // Each kick held for a few steps, as a contact lasts.
                    let m = kicks[(s / 7) % kicks.len()].map(|k| k * if s % 3 == 0 { 1.0 } else { 0.7 });
                    let mut bare = car.clone();
                    let tires = bare.step(&c, dt);
                    car.set_kingpin_kick(m, CAP);
                    let out = car.step(&c, dt);
                    if m == [0.0; 2] {
                        assert_eq!(out, tires);
                        continue;
                    }
                    kicked += 1;
                    let rim = m[0] * tires.corners[FL].kingpin_gear + m[1] * tires.corners[FR].kingpin_gear;
                    let k = out.kick_torque;
                    assert!(k.abs() <= CAP + 1e-9 && k * rim > 0.0, "kick {k} for {rim}");
                    if rim.abs() > CAP {
                        capped += 1;
                        assert!((k.abs() - CAP).abs() < 1e-9);
                    } else {
                        assert!((k - rim).abs() < 1e-12 * rim.abs().max(1.0));
                    }
                    assert!((out.rack_torque - (tires.rack_torque + k)).abs() < 1e-9 * out.rack_torque.abs().max(1.0));
                    // The steering yields to it in the same step.
                    assert_ne!(car.corners[FL].rack_yield, bare.corners[FL].rack_yield);
                    let (rim, rack) = (out.steering_torque, out.rack_torque);
                    match &assist {
                        None => assert_eq!((rim, out.assist_torque), (rack, 0.0)),
                        Some(_) => {
                            assert!(rim.abs() <= rack.abs() && rim * rack >= 0.0, "rim {rim} against rack {rack} (kick {k})");
                            assert_eq!(rim, rack - out.assist_torque);
                        }
                    }
                }
                assert!(kicked > 1000 && capped > 100, "{kicked} kicked, {capped} capped");
            }
            // Held: the assist settles on the split of the rack's torque
            // with the kick, as for the tires' own.
            let mut car = car_with(|p| p.steering.assist = Some(crate::steering::tests::test_assist()));
            drive(&mut car, 15.0, 0.8, 2.0, dt);
            let c = Controls { steering_wheel_angle: 0.8, ..Controls::default() };
            let mut out = CarOutput::default();
            for _ in 0..(0.5 / dt) as usize {
                car.set_kingpin_kick([40.0, 0.0], CAP);
                out = car.step(&c, dt);
            }
            assert!(out.kick_torque > 2.0);
            let split = car.definition().params.steering.assist.as_ref().unwrap().split(out.rack_torque, car.body_velocity().x);
            assert!((out.assist_torque - split).abs() < 0.02 * split.abs(), "{} vs {split}", out.assist_torque);
        }
    }

    /// Power steering at rest, the wheel wound to 57 deg and held: the
    /// assist holds still at 1 kHz and 360 Hz (APE-265), and its column
    /// twists less: the rack yields less than without it.
    #[test]
    fn power_steering_rests_quietly() {
        for dt in [1e-3, 1.0 / 360.0] {
            let mut car = car_with(|p| p.steering.assist = Some(crate::steering::tests::test_assist()));
            let n = (1.0 / dt) as usize;
            let c = |s: usize| Controls { steering_wheel_angle: (s as f64 / n as f64).min(1.0), ..Controls::default() };
            let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
            let mut out = CarOutput::default();
            for s in 0..2 * n {
                out = car.step(&c(s), dt);
                if s >= 2 * n - n / 5 {
                    (lo, hi) = (lo.min(out.steering_torque), hi.max(out.steering_torque));
                }
            }
            println!("parked at {:.0} Hz, wheel at 57 deg: rim {lo:.4} .. {hi:.4} N m, rack {:.3}", 1.0 / dt, out.rack_torque);
            assert!(hi - lo < 0.02, "{lo} .. {hi}");
            assert!(out.assist_torque.abs() > 0.5 * out.rack_torque.abs(), "{out:?}");
            let mut bare = car_with(|_| {});
            let mut plain = CarOutput::default();
            for s in 0..2 * n {
                plain = bare.step(&c(s), dt);
            }
            let y = |o: &CarOutput| o.corners[FL].rack_yield.abs() + o.corners[FR].rack_yield.abs();
            assert!(y(&out) < y(&plain), "{} vs {}", y(&out), y(&plain));
        }
    }

    #[test]
    fn cornering_is_step_size_independent() {
        let yaw = |dt: f64| {
            let mut car = new_car();
            car.set_speed(20.0);
            drive(&mut car, 20.0, 8.0 * 2.0_f64.to_radians(), 6.0, dt);
            car.angular_velocity.z
        };
        let (a, b) = (yaw(1.0 / 360.0), yaw(1e-3));
        assert!((a / b - 1.0).abs() < 0.02, "360 Hz {a} vs 1 kHz {b}");
    }

    /// The same material everywhere, on a plane that falls `grade` per metre
    /// towards +x.
    #[derive(Debug)]
    struct Plane {
        grade: f64,
        properties: apex_core::surface::SurfaceProperties,
    }

    impl Surface for Plane {
        fn contact(&self, p: Vec3) -> apex_core::surface::SurfaceContact {
            apex_core::surface::SurfaceContact {
                point: Vec3::new(p.x, p.y, -self.grade * p.x),
                normal: Vec3::new(self.grade, 0.0, 1.0).try_normalize().unwrap(),
                properties: self.properties,
            }
        }
    }

    fn on(grade: f64, grip: f64, rolling_resistance: f64) -> Car {
        let mut car = new_car();
        let properties = apex_core::surface::SurfaceProperties { grip, rolling_resistance };
        car.set_surface(Arc::new(Plane { grade, properties }));
        car.place(0.0, 0.0, 0.0);
        car
    }

    /// Placing the car (a reset) keeps its tires' temperatures, ambient and
    /// thermal-grip setting; Car::new starts them warm (grip factor 1).
    #[test]
    fn place_keeps_tire_temperatures() {
        let mut car = new_car();
        for i in 0..4 {
            assert_eq!(car.wheel(i).thermal_grip(), 1.0);
        }
        let ambient = apex_tire::Ambient::from_celsius(8.0, 12.0);
        car.set_ambient(ambient);
        car.set_tire_temperatures(ambient.air);
        car.set_thermal_grip(false);
        car.place(3.0, 4.0, 1.0);
        assert_eq!(car.tire_temperatures(), [ThermalState::uniform(ambient.air); 4]);
        assert_eq!(car.wheel(RR).ambient(), &ambient);
        assert!(!car.wheel(FL).thermal_grip_enabled());
    }

    #[test]
    fn low_grip_surface_scales_braking() {
        let decel = |grip: f64| {
            let mut car = on(0.0, grip, 0.0);
            drive(&mut car, 0.0, 0.0, 0.5, 1e-3);
            car.set_speed(20.0);
            let v0 = car.body_velocity().x;
            let held = Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() };
            for _ in 0..800 {
                car.step(&held, 1e-3);
            }
            (v0 - car.body_velocity().x) / 0.8
        };
        let (asphalt, grass) = (decel(1.0), decel(0.55));
        assert!(asphalt > 10.0, "asphalt decel {asphalt}");
        let ratio = grass / asphalt;
        assert!((0.45..0.68).contains(&ratio), "grass/asphalt braking {ratio:.2} ({grass:.1} vs {asphalt:.1} m/s^2)");
    }

    #[test]
    fn soft_surface_drags() {
        let coast = |rr: f64| {
            let mut car = on(0.0, 1.0, rr);
            drive(&mut car, 0.0, 0.0, 0.5, 1e-3);
            car.set_speed(15.0);
            let declutched = Controls { clutch: Some(1.0), ..Default::default() };
            for _ in 0..3000 {
                car.step(&declutched, 1e-3);
            }
            car.body_velocity().x
        };
        let extra_loss = coast(0.0) - coast(0.04);
        let expected = 0.04 * GRAVITY * 3.0;
        assert!((extra_loss / expected - 1.0).abs() < 0.2, "extra loss {extra_loss:.2} m/s vs {expected:.2}");
    }

    #[test]
    fn brakes_hold_on_a_slope_and_it_rolls_without() {
        let grade = 0.10;
        let mut car = on(grade, 1.0, 0.0);
        let braked = Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() };
        let start = car.position;
        for _ in 0..3000 {
            car.step(&braked, 1e-3);
        }
        assert!(car.velocity.length() < 0.02, "creeping at {:?}", car.velocity);
        assert!((car.position - start).length() < 0.15, "moved {:?}", car.position - start);
        // The body sits parallel to the slope.
        let pitch = car.orientation.rotate(Vec3::X).z;
        assert!((pitch + grade).abs() < 0.02, "body slope {pitch}");

        let rolling = Controls { clutch: Some(1.0), ..Default::default() };
        for _ in 0..2000 {
            car.step(&rolling, 1e-3);
        }
        // Gravity along the slope less rolling resistance.
        let rr = car.definition().front_tire.structure.rolling_resistance;
        let expected = 2.0 * GRAVITY * (grade.atan().sin() - rr * grade.atan().cos());
        let v = car.body_velocity().x;
        assert!((v / expected - 1.0).abs() < 0.15, "rolled to {v:.2} m/s, expected ~{expected:.2}");
    }

    /// A manoeuvre touching every corner: accelerate, turn in, brake.
    fn manoeuvre(car: &mut Car) -> Vec<CarOutput> {
        let mut outs = Vec::new();
        for k in 0..4000 {
            let t = k as f64 * 1e-3;
            let c = Controls {
                steering_wheel_angle: if t > 1.0 { 0.6 * (t - 1.0).min(1.0) } else { 0.0 },
                throttle: if t < 2.5 { 0.7 } else { 0.0 },
                brake: if t > 3.0 { 0.6 } else { 0.0 },
                clutch: None,
            };
            outs.push(car.step(&c, 1e-3));
        }
        outs
    }

    /// Enveloping filters road detail only: on flat ground and on a plane
    /// (any slope) the results are bit-identical to point contact.
    #[test]
    fn enveloping_leaves_planes_unchanged() {
        for grade in [0.0, 0.08] {
            let run = |enveloping: bool| {
                let mut car = if grade == 0.0 { new_car() } else { on(grade, 1.0, 0.0) };
                car.set_tire_enveloping(enveloping);
                car.set_speed(15.0);
                let outs = manoeuvre(&mut car);
                (outs, car.position, car.velocity, car.orientation, car.angular_velocity)
            };
            let (with, without) = (run(true), run(false));
            assert!(with.0 == without.0, "outputs differ on grade {grade}");
            assert_eq!((with.1, with.2), (without.1, without.2), "state differs on grade {grade}");
            assert_eq!((with.3, with.4), (without.3, without.4), "attitude differs on grade {grade}");
        }
    }

    /// Road along x: z = f(x), level across.
    #[derive(Debug)]
    struct Profile(fn(f64) -> f64);

    impl Surface for Profile {
        fn contact(&self, p: Vec3) -> apex_core::surface::SurfaceContact {
            apex_core::surface::SurfaceContact {
                point: Vec3::new(p.x, p.y, (self.0)(p.x)),
                normal: Vec3::Z,
                properties: apex_core::surface::SurfaceProperties::ASPHALT,
            }
        }
    }

    /// Peak front-left load [N] and peak |travel rate| [m/s] rolling over
    /// `road` at `speed` (coasting, clutch in), point contact or enveloping.
    fn over(road: fn(f64) -> f64, speed: f64, enveloping: bool) -> (f64, f64) {
        let mut car = new_car();
        car.set_surface(Arc::new(Profile(road)));
        car.set_tire_enveloping(enveloping);
        car.place(-5.0, 0.0, 0.0);
        for _ in 0..1500 {
            car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
        }
        car.set_speed(speed);
        let (mut load, mut rate): (f64, f64) = (0.0, 0.0);
        while car.position.x < 4.0 {
            let out = car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
            load = load.max(out.corners[FL].fz);
            rate = rate.max(car.corners[FL].travel_rate.abs());
        }
        (load, rate)
    }

    /// A 20 mm square step: point contact compresses the tire by the full
    /// 20 mm in one step; the enveloping tire climbs it over ~0.14 m. That
    /// is slow next to the 19 Hz wheel hop at walking pace, so the peak load
    /// drops a lot; at 20 m/s the climb takes 7 ms, still quick for the
    /// unsprung mass, and the peak drops only a little.
    #[test]
    fn enveloping_softens_a_square_step() {
        let step = |x: f64| if x >= 0.0 { 0.02 } else { 0.0 };
        let mut ratio = vec![];
        for speed in [2.0, 5.0, 20.0] {
            let (point, cams) = (over(step, speed, false), over(step, speed, true));
            println!(
                "20 mm step at {speed:>2.0} m/s, front left: peak load {:.0} -> {:.0} N, peak travel rate {:.2} -> {:.2} m/s",
                point.0, cams.0, point.1, cams.1
            );
            assert!(cams.0 < point.0 && cams.1 <= point.1 * 1.01, "worse at {speed} m/s: {cams:?} vs {point:?}");
            ratio.push(cams.0 / point.0);
        }
        assert!(ratio[0] < 0.75, "walking pace peak load ratio {:.2}", ratio[0]);
        assert!(ratio.windows(2).all(|w| w[1] > w[0]), "relief should shrink with speed: {ratio:?}");
    }

    /// A 15 mm high, 80 mm long (1 - cos) bump, about the patch length:
    /// bridged in part, so the peak load drops. The effective bump is lower
    /// but longer (the cams touch it before and after the contact point),
    /// so at 20 m/s it lasts long enough to move the wheel more: the peak
    /// travel rate goes up.
    #[test]
    fn enveloping_bridges_a_short_bump() {
        let bump = |x: f64| if (0.0..0.08).contains(&x) { 0.0075 * (1.0 - (std::f64::consts::TAU * x / 0.08).cos()) } else { 0.0 };
        let (point, cams) = (over(bump, 20.0, false), over(bump, 20.0, true));
        println!("15 x 80 mm bump at 20 m/s, front left: peak load {:.0} -> {:.0} N, peak travel rate {:.2} -> {:.2} m/s", point.0, cams.0, point.1, cams.1);
        assert!(cams.0 < 0.85 * point.0, "peak load {:.0} vs {:.0} N", cams.0, point.0);
    }

    /// The car file's suspension without its linkage, bump stops and droop
    /// limits.
    fn linear_car() -> Car {
        car_with(|p| {
            for axle in [&mut p.front, &mut p.rear] {
                axle.make_linear();
            }
        })
    }

    /// Near ride height (gentle cornering, a few mm of travel, nowhere near
    /// the stops) the linkage behaves as the linear model it was built from.
    #[test]
    fn linkage_matches_the_linear_model_near_ride_height() {
        let gentle = |car: &mut Car| {
            car.set_speed(20.0);
            let out = drive(car, 20.0, 8.0 * 0.75_f64.to_radians(), 8.0, 1e-3);
            (out, car.angular_velocity.z)
        };
        // The linear car has no rack, so no steering stiffness (APE-252):
        // compare it with a rigid steering.
        let (mut lin, mut non) = (linear_car(), car_with(|p| p.steering.stiffness = None));
        assert!(non.corner_kinematics(FL).is_linkage() && !lin.corner_kinematics(FL).is_linkage());
        let ((a, ra), (b, rb)) = (gentle(&mut lin), gentle(&mut non));
        assert!(b.corners.iter().all(|c| c.stop_force == 0.0));
        assert!((rb / ra - 1.0).abs() < 0.005, "yaw rate {rb} vs {ra}");
        assert!((b.steering_torque / a.steering_torque - 1.0).abs() < 0.01, "{} vs {}", b.steering_torque, a.steering_torque);
        for i in 0..4 {
            let (x, y) = (&a.corners[i], &b.corners[i]);
            assert!((y.fz - x.fz).abs() < 0.005 * x.fz, "corner {i}: {} vs {} N", y.fz, x.fz);
            assert!((y.travel - x.travel).abs() < 0.2e-3, "corner {i}: {} vs {} m", y.travel, x.travel);
            assert!((y.camber - x.camber).abs() < 0.01_f64.to_radians(), "corner {i}");
        }
        // And at rest: same ride height and loads.
        let (mut lin, mut non) = (linear_car(), new_car());
        for _ in 0..2000 {
            lin.step(&Controls::default(), 1e-3);
            non.step(&Controls::default(), 1e-3);
        }
        assert!((lin.position.z - non.position.z).abs() < 1e-6);
    }

    /// Lifted clear of the ground, every wheel hangs at its droop limit
    /// (not at the spring's free length below it), and the car lands again.
    #[test]
    fn wheels_hang_at_the_droop_limit() {
        let mut car = new_car();
        for _ in 0..1000 {
            car.step(&Controls::default(), 1e-3);
        }
        car.position.z += 0.6;
        car.velocity = Vec3::ZERO;
        let mut hanging = [0.0; 4];
        let mut airborne = true;
        for _ in 0..250 {
            let out = car.step(&Controls::default(), 1e-3);
            airborne &= out.corners.iter().all(|c| c.fz == 0.0);
            hanging = out.corners.map(|c| c.travel);
        }
        assert!(airborne, "touched down early");
        let p = &car.definition().params;
        for (i, t) in hanging.iter().enumerate() {
            let limit = if i < RL { p.front.droop_limit } else { p.rear.droop_limit }.unwrap();
            // Held there by the stop against the spring preload: a couple of
            // mm into the stiff rubber, no further.
            assert!(*t < -limit && *t > -limit - 0.004, "corner {i}: travel {t} vs limit -{limit}");
        }
        let mut out = CarOutput::default();
        for _ in 0..3000 {
            out = car.step(&Controls::default(), 1e-3);
        }
        assert!((fz(&out).iter().sum::<f64>() / weight(&car) - 1.0).abs() < 1e-3);
        assert!(out.corners.iter().all(|c| c.stop_force == 0.0));
    }

    /// Peak front-left travel [m] and bump-stop force [N], full braking from
    /// 20 m/s on `road` from x = -5 m to x = 3 m.
    fn braking_over(car: &mut Car, road: fn(f64) -> f64) -> (f64, f64) {
        car.set_surface(Arc::new(Profile(road)));
        car.place(-5.0, 0.0, 0.0);
        for _ in 0..1500 {
            car.step(&Controls { clutch: Some(1.0), ..Default::default() }, 1e-3);
        }
        car.set_speed(20.0);
        let (mut travel, mut stop): (f64, f64) = (0.0, 0.0);
        while car.position.x < 3.0 {
            let out = car.step(&Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() }, 1e-3);
            travel = travel.max(out.corners[FL].travel);
            stop = stop.max(out.corners[FL].stop_force);
        }
        (travel, stop)
    }

    /// The stiff stops stay stable at the coarse 360 Hz step: a dropped car
    /// hangs at its droop limits without ringing, and a 60 mm drop onto the
    /// wheels (rubbers deep in) settles back to its ride height.
    #[test]
    fn stops_are_stable_at_360_hz() {
        let dt = 1.0 / 360.0;
        let mut car = new_car();
        for _ in 0..720 {
            car.step(&Controls::default(), dt);
        }
        let rest = car.position.z;
        car.position.z += 1.0;
        car.velocity = Vec3::ZERO;
        let mut swing: [(f64, f64); 4] = [(f64::MAX, f64::MIN); 4];
        for n in 0..150 {
            let out = car.step(&Controls::default(), dt);
            assert!(out.corners.iter().all(|c| c.fz == 0.0), "touched down early");
            if n >= 100 {
                // 0.28-0.42 s into the fall, on the stops since ~0.18 s: the
                // wheels should hang still.
                for (s, c) in swing.iter_mut().zip(out.corners.iter()) {
                    *s = (s.0.min(c.travel), s.1.max(c.travel));
                }
            }
        }
        for (i, (lo, hi)) in swing.iter().enumerate() {
            assert!(hi - lo < 0.2e-3, "corner {i} rings at the droop limit: {lo} .. {hi}");
        }
        // Land, then drop it from 60 mm onto its wheels.
        for _ in 0..1080 {
            car.step(&Controls::default(), dt);
        }
        car.position.z = rest + 0.06;
        car.velocity = Vec3::new(0.0, 0.0, -1.5);
        let mut peak_stop: f64 = 0.0;
        let mut out = CarOutput::default();
        for _ in 0..1080 {
            out = car.step(&Controls::default(), dt);
            peak_stop = peak_stop.max(out.corners.iter().map(|c| c.stop_force).fold(0.0, f64::max));
        }
        println!("360 Hz: drop at 1.5 m/s, peak bump-stop force {peak_stop:.0} N");
        assert!(peak_stop > 0.0, "the drop should reach the rubbers");
        // Back to ride height within a millimetre (the tires keep a little
        // lateral wind-up from the bounce).
        assert!((car.position.z - rest).abs() < 1e-3, "settled {} vs {rest}", car.position.z);
        assert!(out.corners.iter().all(|c| c.stop_force == 0.0 && c.travel.abs() < 0.005));
    }

    /// The rubbers' hysteresis (APE-73) takes energy out of a landing: the
    /// net work done on the front-left rubber (its force over its travel,
    /// in and out again) is what it lost; elastic rubbers give it all back.
    /// The same at 1 kHz and 360 Hz, and smooth: the rubber's force rises
    /// and falls once per hit, no chatter at the reversals. Its
    /// rate-dependent damping (APE-237) takes more, as smoothly.
    #[test]
    fn rubber_hysteresis_absorbs_a_landing_without_chatter() {
        let landing_with = |hysteresis: f64, damping: f64, dt: f64| {
            let mut car = car_with(|p| {
                for axle in [&mut p.front, &mut p.rear] {
                    let b = axle.bump_stop.as_mut().unwrap();
                    (b.hysteresis, b.damping) = (hysteresis, damping);
                }
            });
            for _ in 0..(2.0 / dt) as usize {
                car.step(&Controls::default(), dt);
            }
            car.position.z += 0.06;
            car.velocity = Vec3::new(0.0, 0.0, -1.5);
            let (mut work, mut prev, mut turns, mut rising, mut last_force) = (0.0, 0.0, 0, true, 0.0);
            for _ in 0..(1.5 / dt) as usize {
                let out = car.step(&Controls::default(), dt);
                let (q, f) = (out.corners[FL].travel, out.corners[FL].stop_force.max(0.0));
                work += 0.5 * (f + last_force) * (q - prev);
                if f > 0.0 && last_force > 0.0 && (f > last_force) != rising {
                    rising = !rising;
                    turns += 1;
                }
                (prev, last_force) = (q, f);
            }
            (work, turns)
        };
        let landing = |hysteresis: f64, dt: f64| landing_with(hysteresis, 0.0, dt);
        let mut lost = Vec::new();
        for dt in [1e-3, 1.0 / 360.0] {
            let ((elastic, _), (damped, turns)) = (landing(0.0, dt), landing(0.15, dt));
            println!("landing at {:.0} Hz: front-left rubber gives back all but {elastic:.3} J elastic, {damped:.3} J with hysteresis 0.15 ({turns} turns of its force)", 1.0 / dt);
            // (Elastic: what is left is the sum's discretisation, ~5 % of
            // the loss at 360 Hz.)
            assert!(damped > 1.0 && elastic.abs() < 0.1 * damped, "{elastic} {damped}");
            assert!(turns <= 4, "the rubber's force chatters: {turns} turns");
            lost.push(damped);
            let (viscous, turns) = landing_with(0.15, 200.0, dt);
            println!("  with damping 50 / 200 N s/m as well: {:.3} / {viscous:.3} J ({turns} turns)", landing_with(0.15, 50.0, dt).0);
            assert!(viscous > damped * 1.05 && turns <= 4, "{viscous} vs {damped}, {turns} turns");
        }
        assert!((lost[1] / lost[0] - 1.0).abs() < 0.15, "1 kHz {} J vs 360 Hz {} J", lost[0], lost[1]);
    }

    /// Full braking alone dives the front ~10 mm, short of the rubbers (20 mm).
    /// Braking up a kerb-like 30 mm ramp (0.25 m long, as Apex Park's kerb
    /// edge) adds the climb: the rubbers take it. The peak is the wheel
    /// thrown up the ramp faster than the body follows, so a soft rubber
    /// trims it only a little (32.1 -> 31.3 mm, 564 N on the rubber).
    #[test]
    fn bump_stops_catch_a_kerb_under_braking() {
        let gap = new_car().definition().params.front.bump_stop.expect("front bump stop").gap;
        let (flat, flat_stop) = braking_over(&mut new_car(), |_| 0.0);
        assert!(flat < gap && flat > 0.005 && flat_stop == 0.0, "flat braking {flat} m");
        let kerb = |x: f64| 0.03 * (x / 0.25).clamp(0.0, 1.0);
        let (free, _) = braking_over(&mut linear_car(), kerb);
        let (held, stop) = braking_over(&mut new_car(), kerb);
        println!(
            "braking onto a 30 mm kerb ramp at 20 m/s, front-left peak travel: {:.1} mm without stops, {:.1} mm with (rubber at {:.0} mm, peak {stop:.0} N); flat {:.1} mm",
            free * 1e3,
            held * 1e3,
            gap * 1e3,
            flat * 1e3
        );
        assert!(free > gap + 0.005, "springs alone {free} m");
        assert!(held > gap && held < free - 0.0005, "{held} vs {free}");
        assert!(stop > 300.0, "stop force {stop}");
    }

    /// A tank in the car file changes nothing until the car is given fuel
    /// (APE-189): bit for bit the states of the car without one; and back
    /// to that with `set_fuel(None)`.
    #[test]
    fn a_tank_without_fuel_changes_nothing() {
        let mut with = new_car();
        let mut without = car_with(|p| p.fuel = None);
        assert!(with.definition().params.fuel.is_some());
        let c = Controls { steering_wheel_angle: 0.3, throttle: 0.7, ..Default::default() };
        for _ in 0..3000 {
            assert_eq!(with.step(&c, 1e-3), without.step(&c, 1e-3));
        }
        assert_eq!(with.state_digest(), without.state_digest());
        assert!(without.set_fuel(Some(1.0)).is_err(), "no tank to fill");
        with.set_fuel(Some(5.0)).unwrap();
        assert_ne!(with.state_digest(), without.state_digest());
        with.set_fuel(None).unwrap();
        assert_eq!(with.state_digest(), without.state_digest());
        assert!(with.set_fuel(Some(-1.0)).is_err());
        with.set_fuel(Some(1e3)).unwrap();
        assert_eq!(with.fuel(), Some(with.definition().params.fuel.unwrap().capacity()), "filled to the brim");
    }

    /// The car with fuel is the `[mass]` car and a point mass at the tank
    /// (APE-189): mass, CG and moments as the two bodies composed directly
    /// (each body's moments moved to the common CG), and at rest the axle
    /// and side loads follow the moved CG, the car still and level enough.
    /// The tank here is exaggerated (40 kg at the front axle, high and to
    /// the left) to make the shifts large.
    #[test]
    fn fuel_moves_the_cg_and_the_inertia() {
        let mut car = car_with(|p| {
            let f = p.fuel.as_mut().unwrap();
            (f.capacity_l, f.from_front_axle, f.height, f.left) = (60.0, 0.2, 0.45, 0.25);
            f.tank = None; // a point mass: no slosh, no level
        });
        let p = car.definition().params.clone();
        let empty = p.mass_properties(0.0);
        assert_eq!((empty.mass, empty.cg, empty.inertia), (500.0, Vec3::ZERO, Vec3::new(55.0, 330.0, 350.0)));
        let fuel = 40.0;
        car.set_fuel(Some(fuel)).unwrap();
        let m = *car.mass_properties();
        let r = p.fuel_position().unwrap();
        let cg = r * (fuel / (p.mass.mass + fuel));
        let about = |mass: f64, at: Vec3| {
            let d = at - cg;
            Vec3::new(d.y * d.y + d.z * d.z, d.x * d.x + d.z * d.z, d.x * d.x + d.y * d.y) * mass
        };
        let inertia = empty.inertia + about(p.mass.mass, Vec3::ZERO) + about(fuel, r);
        assert!((m.mass - 540.0).abs() < 1e-12 && (m.cg - cg).length() < 1e-12, "{m:?}");
        assert!((m.inertia - inertia).length() < 1e-9, "{:?} against {inertia:?}", m.inertia);
        assert!(m.cg.x > 0.08 && m.cg.z > 0.01 && m.cg.y > 0.01, "{:?}", m.cg);
        // At rest, engine off (it would burn the fuel and shift the CG).
        car.drivetrain.set_fuel_supply(false);
        let mut out = CarOutput::default();
        for _ in 0..4000 {
            out = car.step(&Controls::default(), 1e-3);
        }
        let f = fz(&out);
        let total: f64 = f.iter().sum();
        let wb = p.geometry.wheelbase;
        let rear_axle = wb * p.mass.weight_front; // behind the reference point
        let front_share = (rear_axle + m.cg.x) / wb;
        assert!((total / (m.mass * GRAVITY) - 1.0).abs() < 1e-3, "total load {total}");
        assert!(((f[FL] + f[FR]) / total - front_share).abs() < 1e-3, "front {} against {front_share}", (f[FL] + f[FR]) / total);
        let left = (f[FL] + f[RL]) / total;
        let track = 0.5 * (p.geometry.track_front + p.geometry.track_rear);
        assert!((left - (0.5 + m.cg.y / track)).abs() < 2e-3, "left {left}");
        assert!(car.velocity.length() < 1e-4 && car.angular_velocity.length() < 1e-4, "creeping at {:?}", car.velocity);
        assert_eq!(out.fuel, fuel, "the engine is off");
    }

    /// Consumption (APE-189): at full throttle at peak power the engine
    /// burns the tank's BSFC on its brake power; it burns a little at idle
    /// and nothing on the overrun; the digest follows the fuel.
    #[test]
    fn burns_its_bsfc_at_full_throttle_a_little_at_idle_and_none_on_the_overrun() {
        let mut car = new_car();
        car.set_fuel(Some(15.0)).unwrap();
        let bsfc = car.definition().params.fuel.unwrap().bsfc_g_per_kwh;
        let mut idle = CarOutput::default();
        for _ in 0..1000 {
            idle = car.step(&Controls::default(), 1e-3);
        }
        let kg_per_hour = idle.fuel_flow * 3600.0;
        assert!((0.1..1.5).contains(&kg_per_hour), "idle {kg_per_hour:.2} kg/h");
        let mut at_peak = None;
        let mut rpm = car.drivetrain().rpm();
        for _ in 0..10_000 {
            let out = car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
            let d = out.drivetrain;
            if (6450.0..6550.0).contains(&rpm) && !d.limiter && d.clutch_slip_rpm.abs() < 1.0 {
                let brake_power = d.engine_torque * rpm * std::f64::consts::TAU / 60.0;
                at_peak = Some(out.fuel_flow / brake_power * 3.6e9);
                break;
            }
            rpm = d.rpm;
        }
        let at_peak = at_peak.expect("never at peak power");
        assert!((at_peak / bsfc - 1.0).abs() < 0.01, "{at_peak:.1} g/kWh against {bsfc}");
        let mut coasting = car.clone();
        coasting.set_speed(30.0);
        for _ in 0..200 {
            let out = coasting.step(&Controls::default(), 1e-3);
            assert_eq!(out.fuel_flow, 0.0, "{} rpm", out.drivetrain.rpm);
        }
        // Deterministic, and the fuel is part of the state.
        let mut twin = car.clone();
        let c = Controls { throttle: 0.6, steering_wheel_angle: 0.2, ..Default::default() };
        for _ in 0..500 {
            assert_eq!(car.step(&c, 1e-3), twin.step(&c, 1e-3));
        }
        assert_eq!(car.state_digest(), twin.state_digest());
        twin.set_fuel(twin.fuel().map(|f| f - 1e-9)).unwrap();
        assert_ne!(car.state_digest(), twin.state_digest());
    }

    /// A full tank slows a power-limited run (100 to 140 km/h at full
    /// throttle in one gear) by most of its share of the mass: the
    /// spinning parts (wheels, engine) and drag do not grow with it.
    #[test]
    fn a_full_tank_slows_acceleration_by_most_of_its_mass_share() {
        let run = |fuel: f64| {
            let mut car = new_car();
            car.set_fuel(Some(fuel)).unwrap();
            car.set_speed(100.0 / 3.6);
            let mut t = 0.0;
            while car.body_velocity().x < 140.0 / 3.6 {
                car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
                t += 1e-3;
                assert!(t < 20.0, "never got there");
            }
            (t, car.mass_properties().mass)
        };
        let (empty, m) = run(1.0);
        let (full, m_full) = run(18.6);
        let ratio = (full / empty - 1.0) / (m_full / m - 1.0);
        println!("100-140 km/h: {empty:.3} s at {m:.1} kg, {full:.3} s at {m_full:.1} kg: {ratio:.2} of the mass share");
        assert!((0.6..1.0).contains(&ratio), "{ratio:.2}");
    }

    /// Run dry (APE-189), the engine starves and dies at full throttle,
    /// and neither auto-start nor the starter brings it back; refuelled,
    /// auto-start does.
    #[test]
    fn runs_dry_and_restarts_when_refuelled() {
        let mut car = new_car();
        car.set_fuel(Some(0.01)).unwrap();
        let mut dry_at = None;
        for i in 0..8000 {
            let out = car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3);
            if out.fuel == 0.0 && dry_at.is_none() {
                dry_at = Some(i);
            }
        }
        let dry_at = dry_at.expect("never ran dry");
        assert!((500..6000).contains(&dry_at), "dry after {dry_at} ms");
        assert!(car.drivetrain().stalled());
        car.set_starter(true);
        for _ in 0..3000 {
            let out = car.step(&Controls { brake: 1.0, ..Default::default() }, 1e-3);
            assert!(out.drivetrain.stalled && out.fuel_flow == 0.0);
        }
        car.set_starter(false);
        car.set_fuel(Some(2.0)).unwrap();
        for _ in 0..2000 {
            car.step(&Controls { brake: 1.0, ..Default::default() }, 1e-3);
        }
        assert!(!car.drivetrain().stalled(), "{} rpm", car.drivetrain().rpm());
    }

    /// With a tank box (APE-220) the fuel rests half its level over the
    /// floor: a full tank where APE-189 put it, lower as it empties. A
    /// set-up fuel load puts the car at its design ride height with that
    /// much aboard; set up empty it sits lower.
    #[test]
    fn the_fuel_sinks_as_the_tank_empties_and_the_springs_can_carry_it() {
        let p = new_car().definition().params.clone();
        let f = p.fuel.unwrap();
        let t = f.tank.unwrap();
        let full = p.fuel_position_at(f.capacity()).unwrap();
        assert!((full - p.fuel_position().unwrap()).length() < 1e-12);
        let low = p.fuel_position_at(0.1 * f.capacity()).unwrap();
        let drop = full.z - low.z;
        assert!((drop - 0.45 * t.level(f.capacity_l)).abs() < 1e-12, "{drop}");
        // Ride height at rest with 20 l, set up empty and set up for 20 l.
        let settle = |setup_l: f64| {
            let mut car = car_with(|p| p.fuel.as_mut().unwrap().setup_l = setup_l);
            car.set_fuel(Some(20.0 * f.density_kg_per_l)).unwrap();
            let mut out = CarOutput::default();
            for _ in 0..4000 {
                out = car.step(&Controls { brake: 1.0, ..Default::default() }, 1e-3);
            }
            out.corners.map(|c| c.travel)
        };
        let empty = settle(0.0);
        let set_up = settle(20.0);
        assert!(set_up.iter().all(|t| t.abs() < 2e-4), "set up for 20 l: {set_up:?}");
        assert!(empty[RL] > 3e-4 && empty[RL] > empty[FL], "set up empty, the rear sinks most: {empty:?}");
    }

    /// The surface rings at the tank's first sloshing mode and dies away
    /// at the damping's rate. In the air the chassis recoils against the
    /// fuel: the CG keeps its horizontal momentum while the reference
    /// point swings (on the ground the tires take the force).
    #[test]
    fn slosh_rings_at_the_tanks_frequency_and_the_chassis_recoils() {
        let mut car = new_car();
        let f = car.definition().params.fuel.unwrap();
        let t = f.tank.unwrap();
        let litres = 12.0;
        car.set_fuel(Some(litres * f.density_kg_per_l)).unwrap();
        for _ in 0..3000 {
            car.step(&Controls { brake: 1.0, ..Default::default() }, 1e-3);
        }
        // Tip the surface: the fuel piled to the left (slope across 0.15).
        let mut airborne = car.clone();
        car.tank.as_mut().unwrap().slope = [0.0, 0.15];
        let mut ys = Vec::new();
        for _ in 0..6000 {
            let out = car.step(&Controls { brake: 1.0, ..Default::default() }, 1e-3);
            ys.push(out.fuel_tank.slosh[1]);
        }
        // Period from the downward zero crossings, damping from peaks.
        let crossings: Vec<usize> = (1..ys.len()).filter(|&i| ys[i - 1] > 0.0 && ys[i] <= 0.0).collect();
        let period = (crossings[2] - crossings[1]) as f64 * 1e-3;
        let h = t.level(litres);
        let w = crate::fuel::TankParams::slosh_omega(t.width, h, GRAVITY);
        let zeta = t.slosh_damping;
        let expected = 2.0 * std::f64::consts::PI / (w * (1.0 - zeta * zeta).sqrt());
        assert!((period / expected - 1.0).abs() < 0.05, "period {period} s against {expected} s");
        let peak = |a: usize, b: usize| ys[a..b].iter().fold(0.0_f64, |m, y| m.max(*y));
        let ratio = peak(crossings[1], crossings[2]) / peak(crossings[0], crossings[1]);
        let expected_ratio = (-2.0 * std::f64::consts::PI * zeta / (1.0 - zeta * zeta).sqrt()).exp();
        assert!((ratio / expected_ratio - 1.0).abs() < 0.15, "decay {ratio} against {expected_ratio}");
        assert!(ys.last().unwrap().abs() < 1e-4, "settled: {}", ys.last().unwrap());
        // Two metres up, falling free: the fuel swings, the CG does not.
        airborne.position.z += 2.0;
        airborne.tank.as_mut().unwrap().slope = [0.0, 0.15];
        airborne.step(&Controls::default(), 1e-3); // the tipped fuel's mass properties
        let cg = |c: &Car| c.position + c.orientation.rotate(c.mass.cg);
        let (cg0, ref0) = (cg(&airborne), airborne.position);
        let (mut max_ref, mut max_cg) = (0.0_f64, 0.0_f64);
        for _ in 0..300 {
            airborne.step(&Controls::default(), 1e-3);
            max_ref = max_ref.max((airborne.position - ref0).y.abs());
            max_cg = max_cg.max((cg(&airborne) - cg0).y.abs());
        }
        assert!(max_ref > 1e-4 && max_cg < 0.01 * max_ref, "reference moved {max_ref}, CG {max_cg}");
    }

    /// A long corner with the tank nearly empty (APE-220): the fuel piles
    /// to the outside, the pickup sucks air, the float bowl runs out and
    /// the engine cuts; with more fuel aboard it runs on. The steady g at
    /// which the pickup uncovers rises as the tank fills.
    #[test]
    fn a_long_corner_on_a_low_tank_starves_the_engine() {
        let def = new_car().definition().clone();
        let f = def.params.fuel.unwrap();
        let t = f.tank.unwrap();
        let lateral: Vec<f64> = [0.5, 2.0, 5.0, 10.0].iter().map(|l| t.starvation_g(*l, true).unwrap_or(f64::INFINITY)).collect();
        assert!(lateral.windows(2).all(|w| w[0] < w[1]), "{lateral:?}");
        assert!(lateral[0] < 0.3 && lateral[3] > 1.0, "{lateral:?}");
        assert_eq!(t.starvation_g(f.capacity_l, true), None, "a brim-full tank cannot slosh");
        let run = |litres: f64| {
            let mut car = Car::new(def.clone());
            car.set_fuel(Some(litres * f.density_kg_per_l)).unwrap();
            car.set_speed(16.0);
            let mut starved_at = None;
            for i in 0..30_000 {
                let err = 16.0 - car.body_velocity().x;
                let controls = Controls { steering_wheel_angle: 1.4, throttle: (0.5 * err).clamp(0.0, 1.0), ..Default::default() };
                let out = car.step(&controls, 1e-3);
                if out.fuel_tank.starved && starved_at.is_none() {
                    starved_at = Some((i, out.acceleration.y / GRAVITY));
                }
            }
            starved_at
        };
        let (at, g) = run(0.4).expect("starved on 0.4 l");
        assert!(at > 500 && g > 0.6, "starved after {at} ms at {g} g");
        assert_eq!(run(15.0), None, "15 l aboard");
    }

    /// Starved, the engine cuts; once the fuel covers the pickup again the
    /// collector refills and the engine fires (auto-start, in neutral).
    #[test]
    fn a_starved_engine_fires_again_when_fed() {
        let mut car = new_car();
        let f = car.definition().params.fuel.unwrap();
        car.set_fuel(Some(1.0 * f.density_kg_per_l)).unwrap();
        let mut starved = false;
        for _ in 0..30_000 {
            car.tank.as_mut().unwrap().slope = [0.0, -2.0]; // held piled to the right
            let out = car.step(&Controls { throttle: 0.3, brake: 1.0, clutch: Some(1.0), ..Default::default() }, 1e-3);
            if out.fuel_tank.starved {
                starved = true;
                break;
            }
        }
        assert!(starved, "never starved");
        let out = car.step(&Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() }, 1e-3);
        assert!(out.drivetrain.stalled && out.fuel_flow == 0.0, "{:?}", out.drivetrain);
        let mut out = out;
        for _ in 0..3000 {
            out = car.step(&Controls { brake: 1.0, clutch: Some(1.0), ..Default::default() }, 1e-3);
        }
        assert!(!out.fuel_tank.starved && !out.drivetrain.stalled, "{:?}", out.fuel_tank);
    }

    /// A pit stop (APE-220) pours at the tank's refuelling rate up to the
    /// target and no further.
    #[test]
    fn refuelling_pours_at_the_rigs_rate() {
        let mut car = new_car();
        let f = car.definition().params.fuel.unwrap();
        assert!(car.refuel(5.0, 1.0).is_err(), "no fuel modelled");
        car.set_fuel(Some(0.0)).unwrap();
        let target = 10.0 * f.density_kg_per_l;
        let mut seconds = 0.01;
        while !car.refuel(target, 0.01).unwrap() {
            seconds += 0.01;
        }
        assert!((seconds - 10.0 / f.refuel_l_per_s).abs() < 0.02, "{seconds} s");
        assert_eq!(car.fuel(), Some(target));
        assert!(car.refuel(1e3, 1e3).unwrap() && car.fuel() == Some(f.capacity()), "to the brim at most");
    }

    /// The steering axis rides with the upright: in front bump (anti-dive
    /// geometry) its top pitches rearward and camber gain leans it inboard,
    /// so caster and KPI grow.
    #[test]
    fn kingpin_axis_follows_the_travel() {
        let mut car = new_car();
        car.step(&Controls::default(), 1e-3);
        let rest = car.kingpin(FL).unwrap().axis();
        car.set_speed(30.0);
        let mut travel = 0.0;
        for _ in 0..600 {
            travel = car.step(&Controls { brake: 0.8, clutch: Some(1.0), ..Default::default() }, 1e-3).corners[FL].travel;
        }
        let dived = car.kingpin(FL).unwrap().axis();
        assert!(travel > 0.006, "travel {travel}");
        let caster = |e: Vec3| (-e.x).atan2(e.z);
        let kpi = |e: Vec3| (-e.y).atan2(e.z);
        let pose = car.corner_kinematics(FL).pose(travel);
        assert!((caster(dived) - caster(rest) + pose.pitch).abs() < 1e-3, "caster {} -> {}", caster(rest), caster(dived));
        assert!((kpi(dived) - kpi(rest) + pose.camber).abs() < 1e-3, "kpi {} -> {}", kpi(rest), kpi(dived));
        assert!(caster(dived) > caster(rest) && kpi(dived) > kpi(rest));
    }

    /// Full pedal from `kmh` with `pedal`: distance [m], the brakes' heat
    /// summed over the stop [J], and the car at the end.
    fn stop(mut car: Car, kmh: f64, pedal: f64, dt: f64) -> (f64, f64, Car) {
        car.set_speed(kmh / 3.6);
        let (mut distance, mut heat) = (0.0, 0.0);
        while car.body_velocity().x > 0.2 {
            let out = car.step(&Controls { brake: pedal, clutch: Some(1.0), ..Default::default() }, dt);
            distance += car.body_velocity().x * dt;
            heat += out.corners.iter().map(|c| c.brake.power).sum::<f64>() * dt;
        }
        (distance, heat, car)
    }

    /// The hardware brakes (APE-188) with the pads in their window brake as
    /// the compact form with the same torque and bias did, and a compact
    /// `[brakes]` has constant friction and no temperatures.
    #[test]
    fn warm_brakes_stop_as_the_compact_form_and_compact_has_no_temperatures() {
        let warm = new_car();
        let b = &warm.definition().params.brakes;
        assert!((b.max_torque() - 2150.0).abs() < 0.5 && (b.front_bias() - 0.6).abs() < 1e-4, "{} {}", b.max_torque(), b.front_bias());
        let compact = car_with(|p| p.brakes = crate::BrakeParams::constant(2150.0, 0.6));
        assert_eq!(compact.brake_temperatures(), None);
        let (d_warm, _, _) = stop(warm, 100.0, 0.6, 1e-3);
        let (d_compact, heat, mut after) = stop(compact, 100.0, 0.6, 1e-3);
        assert!((d_warm - d_compact).abs() < 0.01, "{d_warm} vs {d_compact} m");
        assert!(heat > 0.0);
        after.set_brake_temperatures(1000.0);
        let out = after.step(&Controls { brake: 1.0, ..Default::default() }, 1e-3);
        assert_eq!(after.brake_temperatures(), None);
        assert_eq!((out.corners[FL].brake.capacity, out.corners[FL].brake.friction, out.corners[FL].brake.temperatures), (645.0, 1.0, None));
    }

    /// The brakes take the car's kinetic energy (less drag and rolling)
    /// as heat, and the discs rise by their share over their heat
    /// capacity; cold pads bite less, the stop is longer. The same at
    /// 1 kHz and 360 Hz.
    #[test]
    fn a_stop_heats_the_discs_by_the_energy_and_cold_pads_bite_less() {
        let mut cold = new_car();
        cold.set_brake_temperatures(293.15);
        // 0.5 pedal: under the lock-up, so the brakes take the energy.
        let (d_cold, heat, after) = stop(cold, 100.0, 0.5, 1e-3);
        let kinetic = 0.5 * 500.0 * (100.0_f64 / 3.6).powi(2);
        assert!(heat < kinetic && heat > 0.88 * kinetic, "{heat} J of {kinetic}");
        let t = after.brake_temperatures().unwrap();
        let front = &after.definition().params.brakes.front.as_ref().unwrap();
        let disc_share = 1.0 - front.pad.heat_share;
        // The front discs' share of the heat (60 % bias at equal friction).
        let ideal = 0.6 * heat / 2.0 * disc_share / front.disc.heat_capacity;
        let rise = t[FL].disc - 293.15;
        assert!(rise > 0.85 * ideal && rise < 1.05 * ideal, "{rise} K vs {ideal}");
        assert!(t[FL].disc > t[FL].pad && t[FL].pad > 293.15 && t[RL].disc > 293.15, "{t:?}");
        assert!((t[FL].disc - t[FR].disc).abs() < 0.5, "{t:?}");
        let (d_warm, _, _) = stop(new_car(), 100.0, 0.5, 1e-3);
        assert!(d_cold > 1.08 * d_warm, "cold {d_cold} m, warm {d_warm} m");
        // 360 Hz.
        let mut slow = new_car();
        slow.set_brake_temperatures(293.15);
        let (d_slow, _, after_slow) = stop(slow, 100.0, 0.5, 1.0 / 360.0);
        let ts = after_slow.brake_temperatures().unwrap();
        assert!((ts[FL].disc - t[FL].disc).abs() < 0.01 * rise, "{ts:?} vs {t:?}");
        assert!((d_slow - d_cold).abs() < 0.01 * d_cold, "{d_slow} vs {d_cold}");
    }

    /// Brake temperatures are state: in the digest, kept by `place`, set
    /// and restored as a whole.
    #[test]
    fn brake_temperatures_are_state() {
        let mut car = new_car();
        let warm = car.brake_temperatures().unwrap();
        let front = car.definition().params.brakes.front.clone().unwrap();
        assert_eq!(warm[FL], front.warm());
        let d0 = car.state_digest();
        car.set_brake_temperatures(300.0);
        assert_ne!(car.state_digest(), d0);
        assert_eq!(car.brake_temperatures().unwrap(), [crate::BrakeTemperatures::uniform(300.0); 4]);
        car.place(5.0, 0.0, 1.0);
        assert_eq!(car.brake_temperatures().unwrap()[RR].disc, 300.0);
        car.set_brake_states(Some(warm));
        assert_eq!(car.brake_temperatures(), Some(warm));
        car.set_brake_temperatures(300.0);
        car.warm_brakes();
        assert_eq!(car.brake_temperatures(), Some(warm));
        assert_eq!(car.state_digest(), {
            let mut c = new_car();
            c.place(5.0, 0.0, 1.0);
            c.state_digest()
        });
        // The pads' wear is state too, and survives the brakes cooling
        // (APE-222).
        let new = car.pad_thickness().unwrap();
        assert_eq!(new, [12e-3; 4]);
        car.set_pad_thickness(Some([5e-3; 4]));
        let worn = car.state_digest();
        assert_ne!(worn, d0);
        car.set_brake_temperatures(300.0);
        assert_eq!(car.pad_thickness(), Some([5e-3; 4]));
        car.set_pad_thickness(None);
        assert_eq!(car.pad_thickness(), Some([5e-3; 4]));
    }

    /// The pedal's sensor (APE-238) is a setting in the digest; with vapour
    /// in the calipers a travel pedal bites less than a force pedal at the
    /// same reading, and without vapour they agree but for the reserve.
    #[test]
    fn a_travel_pedal_loses_the_vapour_a_force_pedal_pushes_through() {
        use crate::PedalSensor;
        let mut car = new_car();
        let d0 = car.state_digest();
        car.set_brake_pedal(PedalSensor::Travel { reserve: 0.25 });
        assert_ne!(car.state_digest(), d0);
        assert_eq!(car.brake_pedal(), PedalSensor::Travel { reserve: 0.25 });
        let capacity = |sensor: PedalSensor, vapour: f64| {
            let mut c = new_car();
            c.set_brake_pedal(sensor);
            let mut s = c.brake_temperatures().unwrap();
            for t in &mut s {
                t.vapour = vapour;
            }
            c.set_brake_states(Some(s));
            let out = c.step(&Controls { brake: 0.6, clutch: Some(1.0), ..Default::default() }, 1e-3);
            (out.corners[FL].brake.capacity, out.corners[FL].brake.pedal_travel)
        };
        let travel = PedalSensor::Travel { reserve: 0.25 };
        let (force, _) = capacity(PedalSensor::Force, 0.0);
        let (sound, _) = capacity(travel, 0.0);
        assert!((sound / force - 1.25).abs() < 1e-3, "{sound} vs {force}");
        // 0.5 cm^3 in each front caliper: the force pedal pushes through.
        let (force_v, long) = capacity(PedalSensor::Force, 0.5e-6);
        let (travel_v, short) = capacity(travel, 0.5e-6);
        assert!((force_v - force).abs() < 1e-9 && long > short, "{force_v} {long} {short}");
        assert!(travel_v < 0.8 * sound, "{travel_v} vs {sound}");
    }
}
