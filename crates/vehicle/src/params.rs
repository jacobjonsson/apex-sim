//! Car definition files.

use crate::aero::{AeroAttitude, AeroCoefficients, AeroMap};
pub use crate::brakes::BrakeParams;
use crate::steering::{ackermann_fraction, AssistParams, ColumnParams, KingpinGeometry, ProgressiveRack, Rack, SteeringStiffness};
use crate::GRAVITY;
use crate::suspension::{AxleGeometry, BumpStop, Compliance, Hardpoints, LinkageGeometry, TieRodGeometry, Wishbone};
use crate::drivetrain::{CentreDiffParams, ClutchParams, DriveLayout, DrivelineParams, DrivetrainParams, EngineParams, GearboxParams, LsdParams};
use crate::wheel::WheelParams;
use crate::fuel::TankParams;
use apex_core::math::Vec3;
use apex_tire::Tire;
use serde::Deserialize;
use std::fs;
use std::path::Path;
use std::sync::Arc;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CarParams {
    pub mass: MassParams,
    pub geometry: GeometryParams,
    pub front: AxleParams,
    pub rear: AxleParams,
    pub steering: SteeringParams,
    /// Pedal, balance bar and each axle's brakes with their temperatures,
    /// or the compact constant-friction form (see [`crate::brakes`]).
    pub brakes: BrakeParams,
    pub engine: EngineParams,
    pub clutch: ClutchParams,
    pub gearbox: GearboxParams,
    /// Gearbox output to the wheels; `layout` picks the driven axle(s)
    /// (rear by default).
    pub driveline: DrivelineParams,
    /// The rear axle's limited-slip differential (front-wheel drive: the
    /// front's, the only driven axle); absent = open differential.
    #[serde(default)]
    pub lsd: Option<LsdParams>,
    /// All-wheel drive: the front axle's limited-slip differential; absent
    /// = open.
    #[serde(default)]
    pub front_lsd: Option<LsdParams>,
    /// All-wheel drive: the centre differential or coupling (required
    /// there, see [`crate::drivetrain`]).
    #[serde(default)]
    pub centre_diff: Option<CentreDiffParams>,
    pub aero: AeroParams,
    /// Skid blocks under the floor (APE-211, see [`crate::aero`]); absent =
    /// nothing stops the floor at the ground.
    #[serde(default)]
    pub plank: Option<crate::aero::PlankParams>,
    /// The fuel tank (APE-189); absent = none: the car always weighs what
    /// `[mass]` says and the engine never runs dry.
    #[serde(default)]
    pub fuel: Option<FuelParams>,
    /// How the drive tool's robot drives this car; absent = its defaults.
    #[serde(default)]
    pub robot: Option<RobotParams>,
    /// How the drive tool draws this car; absent = the procedural car.
    #[serde(default)]
    pub visual: VisualParams,
    /// Traction control (APE-264, [`crate::aids`]); absent = none. Its
    /// brake intervention needs `[brakes.abs]`.
    #[serde(default)]
    pub traction_control: Option<crate::aids::TractionParams>,
    /// Stability control (APE-264); absent = none. Needs `[brakes.abs]`.
    #[serde(default)]
    pub stability_control: Option<crate::aids::StabilityParams>,
}

/// How the car is drawn (APE-192): rendering only, the physics never reads
/// it.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VisualParams {
    /// A glTF model (`.glb`, relative to data/) whose parts replace the
    /// procedural car's: its body, wheels and steering wheel, each where
    /// the file has it (the naming rules are tools/blender/game_model.py's
    /// and the drive tool's `visual.rs`). Absent: the procedural car.
    #[serde(default)]
    pub model: Option<String>,
}

/// What the reference robot driver (tools/drive, `autopilot`) plans for in
/// this car: a tuning value, not physics.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RobotParams {
    /// Lateral (and braking) acceleration the reference robot plans for
    /// on the racing line, without the downforce [g]; `--ai-level` and the
    /// menu's AI level are shares of it.
    pub pace_g: f64,
}

/// The car as weighed: with its driver (if it has one) and, when the file
/// has a `[fuel]` tank, with that tank empty. Its CG is the car's reference
/// point (`Car::position`, the body frame's origin): fixed in the chassis,
/// so the fuel aboard moves the real CG away from it (see
/// [`MassProperties`]). Without a `[fuel]` table the car weighs this always.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MassParams {
    /// [kg], unsprung masses included.
    pub mass: f64,
    /// CG above the ground at design ride height [m].
    pub cg_height: f64,
    /// Share of the weight on the front axle at rest.
    pub weight_front: f64,
    /// Principal moments about the CG [kg m^2]: roll, pitch, yaw.
    pub inertia: [f64; 3],
}

/// A fuel tank (APE-189). The fuel aboard is a point mass at the tank's
/// centre of mass, sprung, moving with the chassis (with a `[fuel.tank]`
/// box it sinks as the tank empties and sloshes, APE-220), its own
/// moments about that point left out (a few kg m^2 of liquid in a baffled
/// bag). It burns as the engine works: a Willans line, fuel in proportion
/// to the work the combustion does on the pistons (the brake work plus the
/// engine's friction and pumping, `[engine] friction`), so at part load and
/// idle the engine burns more per unit of brake work, and nothing on the
/// overrun (fuel cut). See [`CarParams::indicated_sfc`].
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FuelParams {
    /// Usable capacity [l].
    pub capacity_l: f64,
    /// [kg/l]
    pub density_kg_per_l: f64,
    /// The fuel's centre of mass at design ride height: behind the front
    /// axle [m], above the ground [m] and left of the centreline [m]
    /// (absent: on it).
    pub from_front_axle: f64,
    pub height: f64,
    #[serde(default)]
    pub left: f64,
    /// Brake specific fuel consumption at full throttle at peak power
    /// [g/kWh]: what an engine dyno sheet quotes.
    pub bsfc_g_per_kwh: f64,
    /// The tank as a box (APE-220, [`crate::fuel`]): the fuel's centre of
    /// mass drops as it empties (`height` is a full tank's), sloshes, and
    /// the pickup can suck air. Absent: a point mass fixed at `height`.
    #[serde(default)]
    pub tank: Option<TankParams>,
    /// The fuel load the springs are set up for [l] (APE-220): with this
    /// much aboard the car sits at its design ride height (0: set up empty,
    /// as weighed).
    #[serde(default)]
    pub setup_l: f64,
    /// How fast a pit stop fills the tank [l/s] (APE-220; a gravity rig,
    /// or a pump where the rules allow one).
    #[serde(default = "default_refuel_rate")]
    pub refuel_l_per_s: f64,
}

/// A gravity-fed churn: ~2.5 l/s [est].
fn default_refuel_rate() -> f64 {
    2.5
}

impl FuelParams {
    /// A full tank [kg].
    pub fn capacity(&self) -> f64 {
        self.capacity_l * self.density_kg_per_l
    }
}

/// The rigid body's mass properties with some fuel aboard.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MassProperties {
    /// [kg]
    pub mass: f64,
    /// The CG relative to the reference point (the `[mass]` car's CG),
    /// body frame [m]. Zero with an empty tank.
    pub cg: Vec3,
    /// Principal moments about the CG [kg m^2]: roll, pitch, yaw (the
    /// fuel adds no product of inertia: the axes stay the body's).
    pub inertia: Vec3,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GeometryParams {
    pub wheelbase: f64,
    pub track_front: f64,
    pub track_rear: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AxleParams {
    /// Tire file, relative to the data directory.
    pub tire: String,
    /// Wheel file, relative to the data directory.
    pub wheel: String,
    pub wheel_rate: f64,
    pub bump_damping: f64,
    pub rebound_damping: f64,
    pub anti_roll_rate: f64,
    pub static_camber_deg: f64,
    /// Static toe per wheel [deg], + = toe-in (the wheel's front towards
    /// the centreline) on both sides (APE-381): set with the tie rod's
    /// length at ride height, so the linkage, the bump steer and the
    /// compliance turn the wheel from it. Absent = 0.
    #[serde(default)]
    pub static_toe_deg: f64,
    /// Mass that moves with the wheel per corner [kg]: wheel, tire, upright,
    /// brake, half the links. Part of `mass.mass`.
    pub unsprung_mass: f64,
    /// Kinematics, see [`crate::suspension`].
    pub roll_centre_height: f64,
    pub fv_swing_arm_length: f64,
    pub sv_swing_arm_length: f64,
    pub sv_ic_height: f64,
    /// Toe-in per metre of bump [deg/m].
    pub bump_steer_deg_per_m: f64,
    /// Front-view wishbone hardpoints; absent = kinematics linearised about
    /// ride height (fixed instant centres). With a tie rod, 3D.
    #[serde(default)]
    pub linkage: Option<LinkageParams>,
    /// The left corner's 3D hardpoints, given (instead of `linkage`); the
    /// values above must agree with them at ride height.
    #[serde(default)]
    pub hardpoints: Option<HardpointParams>,
    /// Progressive bump rubber (and its hysteresis); absent = none.
    #[serde(default)]
    pub bump_stop: Option<BumpStop>,
    /// Rebound travel at which the damper tops out [m]; absent = no limit.
    #[serde(default)]
    pub droop_limit: Option<f64>,
    /// Compliance steer and camber under the tire's forces (APE-237);
    /// absent = rigid.
    #[serde(default)]
    pub compliance: Option<Compliance>,
    /// Front only: where a driven front axle's half-shafts run, for the
    /// constant-velocity joints' couple on the uprights (torque steer,
    /// APE-218); absent = each shaft's torque along its wheel's spin axis.
    #[serde(default)]
    pub cv_joints: Option<CvJointParams>,
}

/// A driven front axle's half-shafts as their constant-velocity joints
/// place them (`[front.cv_joints]`, APE-218, see [`crate::steering`]): the
/// shafts run from the differential's joints, fixed in the body, to joints
/// in the uprights, so their angles follow the suspension and the steer.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CvJointParams {
    /// The inner (plunging) joints' centres, left and right, at design
    /// ride height: [x ahead of the axle line, y left of the car's
    /// centreline, z above the ground] [m]. A transverse engine's
    /// differential sits to one side, so its shafts differ in length and
    /// angle.
    pub inner: [[f64; 3]; 2],
    /// The outer joint's centre inboard of the wheel centre, on the spin
    /// axis [m].
    pub outer_inboard: f64,
}

impl CvJointParams {
    /// Each shaft's length (joint to joint) at design ride height [m],
    /// left and right, for wheels of `radius` on a front track `track`
    /// (the static camber ignored).
    pub fn lengths(&self, track: f64, radius: f64) -> [f64; 2] {
        std::array::from_fn(|k| {
            let side = if k == 0 { 1.0 } else { -1.0 };
            let [x, y, z] = self.inner[k];
            let outer = Vec3::new(0.0, side * (0.5 * track - self.outer_inboard), radius);
            (outer - Vec3::new(x, y, z)).length()
        })
    }

    /// Joints for shafts of `lengths` [m] (left, right) running level with
    /// the wheel centres (`height` above the ground) on track `track`,
    /// their inner joints `rise` [m] above them: e.g. a transverse engine's
    /// differential, offset towards the short shaft.
    pub fn for_lengths(lengths: [f64; 2], track: f64, height: f64, rise: f64, outer_inboard: f64) -> Self {
        let half = 0.5 * track - outer_inboard;
        let inner = |side: f64, l: f64| {
            let across = (l * l - rise * rise).max(0.0).sqrt();
            [0.0, side * (half - across), height + rise]
        };
        Self { inner: [inner(1.0, lengths[0]), inner(-1.0, lengths[1])], outer_inboard }
    }

    pub fn validate(&self, track: f64) -> Result<(), String> {
        let [l, r] = self.inner;
        if !(l.iter().chain(&r).all(|v| v.is_finite()) && l[2] > 0.0 && r[2] > 0.0) {
            return Err("front.cv_joints.inner: each joint [x, y, z] finite, above the ground".into());
        }
        if !(l[1] > r[1] && l[1].abs() < 0.5 * track && r[1].abs() < 0.5 * track) {
            return Err("front.cv_joints.inner: the left joint left of the right, both inside the track".into());
        }
        if !(0.0..0.3).contains(&self.outer_inboard) {
            return Err("front.cv_joints.outer_inboard must be in [0, 0.3) m".into());
        }
        Ok(())
    }
}

/// Front-view hardpoints of one side, see [`crate::suspension`]. The
/// wishbones point from their ball joints at the instant centre the linear
/// parameters give, so at ride height both models agree.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LinkageParams {
    /// Lower and upper ball joint heights above the ground [m].
    pub ball_joint_heights: [f64; 2],
    /// Lower and upper wishbone lengths in the front view [m].
    pub arm_lengths: [f64; 2],
    /// Rear only: inclination of the line through the ball joints (top
    /// inboard) [deg] and where it meets the ground inboard of the contact
    /// patch [m]. The front uses the steering axis (`[steering]` kpi_deg and
    /// scrub_radius).
    #[serde(default)]
    pub kpi_deg: Option<f64>,
    #[serde(default)]
    pub scrub_radius: Option<f64>,
    /// The tie rod (rear: the toe link); present = the linkage is solved
    /// in 3D (APE-73, see [`crate::suspension`]).
    #[serde(default)]
    pub tie_rod: Option<TieRodParams>,
    /// Plan-view sweep of the lower and upper wishbones' pivot axes [deg],
    /// positive = the front pivot further inboard (APE-237); needs a
    /// `tie_rod` (the 3D linkage). Absent = unswept.
    #[serde(default)]
    pub sweep_deg: Option<[f64; 2]>,
}

/// A tie rod or toe link for a `[linkage]`, the left side [m].
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TieRodParams {
    /// Outer joint on the upright's steering arm: ahead of the contact
    /// patch (negative: behind), inboard of it, above the ground.
    pub outer: [f64; 3],
    /// Inner joint (rack end, or the toe link's chassis bracket): ahead of
    /// and inboard of the contact patch. Its height is set so the bump
    /// steer at ride height is `bump_steer_deg_per_m`.
    pub inner: [f64; 2],
}

/// A corner's suspension hardpoints, as a manufacturer's or setup sheet
/// gives them: the left side, at design ride height, each [x ahead of the
/// axle line, y left of the car's centreline, z above the ground] [m]. The
/// line through the ball joints is the upright's axis (the steering axis
/// at the front: it must give `[steering]`'s caster, KPI, trail and scrub).
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HardpointParams {
    /// Lower wishbone: front chassis pivot, rear chassis pivot, ball joint.
    pub lower: [[f64; 3]; 3],
    /// Upper wishbone, likewise.
    pub upper: [[f64; 3]; 3],
    /// Tie rod (rear: toe link): inner joint, outer joint.
    pub tie_rod: [[f64; 3]; 2],
}

impl AxleParams {
    /// Drops the linkage or hardpoints, the bump rubber and the droop
    /// limit: kinematics linearised about ride height, linear springs both
    /// ways (the "linear" suspension comparison runs use).
    pub fn make_linear(&mut self) {
        (self.linkage, self.hardpoints, self.bump_stop, self.droop_limit) = (None, None, None, None);
    }

    /// The linear kinematics alone (no linkage).
    pub fn geometry(&self, track: f64) -> AxleGeometry {
        AxleGeometry {
            track,
            roll_centre_height: self.roll_centre_height,
            fv_swing_arm_length: self.fv_swing_arm_length,
            sv_swing_arm_length: self.sv_swing_arm_length,
            sv_ic_height: self.sv_ic_height,
            bump_steer: self.bump_steer_deg_per_m.to_radians(),
            linkage: None,
            hardpoints: None,
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SteeringParams {
    /// Steering-wheel angle / road-wheel angle. Through a rack: the gear
    /// on centre, derived from the hardpoints and checked at load. With a
    /// progressive rack: the gear on centre.
    pub ratio: f64,
    /// Road-wheel lock [deg]; `max_wheel_angle_deg` x `ratio` is the
    /// steering-wheel angle at the lock (through a rack: at its end stops),
    /// with a progressive rack the angle its on-centre gear would need
    /// ([`Self::lock`]).
    pub max_wheel_angle_deg: f64,
    /// Fraction of ideal Ackermann (see
    /// [`crate::steering::ackermann_fraction`]). Through a rack: derived
    /// at the lock and checked at load.
    pub ackermann: f64,
    /// Rack travel per turn of the steering wheel [m] (the pinion's pitch
    /// circumference). Present, and the front corners solved in 3D (a tie
    /// rod), the wheels are steered by moving the rack (APE-223, see
    /// [`crate::steering`]); absent, by `ratio` and `ackermann`.
    #[serde(default)]
    pub rack_travel_per_rev: Option<f64>,
    /// A progressive rack's gear against steering-wheel angle (APE-274,
    /// [`ProgressiveRack`]). Absent: constant.
    #[serde(default)]
    pub progressive: Option<ProgressiveRack>,
    /// Kingpin geometry, see [`crate::steering`]. Trail and scrub radius are
    /// measured at the ground [m]; positive scrub = axis meets the ground
    /// inboard of the contact patch.
    pub mechanical_trail: f64,
    pub caster_deg: f64,
    pub kpi_deg: f64,
    pub scrub_radius: f64,
    pub column: ColumnParams,
    /// How much the column, the rack's mounts and the tie rods yield to
    /// the kingpin moments (APE-252); needs the rack. Absent = rigid.
    #[serde(default)]
    pub stiffness: Option<SteeringStiffness>,
    /// Electric power steering (APE-265, [`AssistParams`]). Absent = none:
    /// the rim carries the rack's whole torque.
    #[serde(default)]
    pub assist: Option<AssistParams>,
}

impl SteeringParams {
    /// The column as the driver feels it at the rim: `[steering.column]`
    /// plus the power steering's motor and gear (APE-265).
    pub fn felt_column(&self) -> ColumnParams {
        match &self.assist {
            None => self.column,
            Some(a) => ColumnParams {
                inertia: self.column.inertia + a.inertia,
                friction: self.column.friction + a.friction,
                damping: self.column.damping + a.damping,
                ..self.column
            },
        }
    }

    /// The rack's travel at steering-wheel angle `angle` [rad], as the
    /// angle the on-centre gear would need for it (APE-274): `angle`
    /// itself without a progressive rack. Not held at the lock.
    pub fn rack_angle(&self, angle: f64) -> f64 {
        self.progressive.as_ref().map_or(angle, |p| p.travel(angle))
    }

    /// [`Self::rack_angle`] in degrees.
    pub fn rack_angle_deg(&self, angle_deg: f64) -> f64 {
        self.progressive.as_ref().map_or(angle_deg, |p| p.travel(angle_deg.to_radians()).to_degrees())
    }

    /// The steering-wheel angle [rad] for a rack travel given as in
    /// [`Self::rack_angle`]: its inverse.
    pub fn steering_wheel_angle(&self, rack_angle: f64) -> f64 {
        self.progressive.as_ref().map_or(rack_angle, |p| p.angle(rack_angle))
    }

    /// The rack's pitch at steering-wheel angle `angle` [rad], relative to
    /// the centre's: d(rack angle)/d(angle), 1 without a progressive rack.
    pub fn pitch(&self, angle: f64) -> f64 {
        self.progressive.as_ref().map_or(1.0, |p| p.gain(angle))
    }

    /// The mean gear [steering-wheel angle per road-wheel angle] at
    /// steering-wheel angle `angle` [rad], Ackermann aside: `ratio` on
    /// centre, quicker towards the lock through a progressive rack
    /// (APE-274), held at the lock.
    pub fn gear(&self, angle: f64) -> f64 {
        let lock = self.lock();
        self.ratio / self.pitch(angle.clamp(-lock, lock))
    }

    /// The steering-wheel angle at the lock [rad]: `max_wheel_angle_deg` x
    /// `ratio` without a progressive rack.
    pub fn lock(&self) -> f64 {
        self.steering_wheel_angle(self.max_wheel_angle_deg.to_radians() * self.ratio)
    }

    /// The mean road-wheel angle [rad] at steering-wheel angle `angle`
    /// [rad], Ackermann aside and not held at the lock: `angle / ratio`
    /// for a constant gear.
    pub fn road_wheel(&self, angle: f64) -> f64 {
        self.rack_angle(angle) / self.ratio
    }

    /// The steering-wheel angle [rad] for a mean road-wheel angle [rad]:
    /// [`Self::road_wheel`]'s inverse.
    pub fn steering_wheel_for(&self, road_wheel: f64) -> f64 {
        self.steering_wheel_angle(road_wheel * self.ratio)
    }

    pub fn kingpin(&self) -> KingpinGeometry {
        KingpinGeometry {
            caster: self.caster_deg.to_radians(),
            kpi: self.kpi_deg.to_radians(),
            trail: self.mechanical_trail,
            scrub: self.scrub_radius,
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AeroParams {
    /// Drag coefficient times frontal area [m^2].
    pub drag_area: f64,
    /// Downforce (-lift) coefficient times area at each axle [m^2]:
    /// `0.5 rho v^2 downforce_front` pushes down on the body above the
    /// front axle, along the body's -z. Absent = no downforce.
    #[serde(default)]
    pub downforce_front: f64,
    #[serde(default)]
    pub downforce_rear: f64,
    /// Height above the ground where the drag acts [m] (its line through
    /// the centre of pressure); above the CG it lifts the nose and loads
    /// the rear.
    /// Absent = at the CG (no moment).
    #[serde(default)]
    pub drag_height: Option<f64>,
    /// How the three coefficients above change with ride height, yaw and
    /// roll (see [`crate::aero`]); they are the car at its design ride
    /// height in straight air. Absent = fixed coefficients.
    #[serde(default)]
    pub map: Option<AeroMap>,
}

impl AeroParams {
    /// Total downforce coefficient times area at the design ride height
    /// [m^2].
    pub fn downforce_area(&self) -> f64 {
        self.downforce_front + self.downforce_rear
    }

    /// Share of the downforce on the front axle at the design ride height
    /// (0 with none).
    pub fn front_share(&self) -> f64 {
        self.reference().front_share()
    }

    /// The coefficients at the design ride height in straight air.
    pub fn reference(&self) -> AeroCoefficients {
        AeroCoefficients { front: self.downforce_front, rear: self.downforce_rear, drag: self.drag_area }
    }

    /// The coefficients at `attitude` (the reference ones without a map).
    pub fn coefficients(&self, attitude: &AeroAttitude) -> AeroCoefficients {
        let r = self.reference();
        match &self.map {
            None => r,
            Some(m) => {
                let [f, b, d] = m.factors(attitude);
                AeroCoefficients { front: r.front * f, rear: r.rear * b, drag: r.drag * d }
            }
        }
    }
}

/// Everything needed to build a [`crate::Car`]: the car file plus the tire
/// and wheel files it references, loaded and validated.
#[derive(Debug, Clone)]
pub struct CarDefinition {
    pub params: CarParams,
    pub front_tire: Arc<Tire>,
    pub rear_tire: Arc<Tire>,
    pub front_wheel: WheelParams,
    pub rear_wheel: WheelParams,
    /// `[visual] model` found in the data directory, if the file names one.
    pub visual_model: Option<std::path::PathBuf>,
}

impl CarDefinition {
    /// Load `car_file` (relative to `data_dir`) and everything it references.
    pub fn load(data_dir: &Path, car_file: &str) -> Result<Self, String> {
        let read = |rel: &str| {
            let p = data_dir.join(rel);
            fs::read_to_string(&p).map_err(|e| format!("reading {}: {e}", p.display()))
        };
        let params: CarParams = toml::from_str(&read(car_file)?).map_err(|e| format!("{car_file}: {e}"))?;
        params.validate()?;
        let tire = |rel: &str| -> Result<Arc<Tire>, String> {
            Ok(Arc::new(Tire::from_toml_str(&read(rel)?).map_err(|e| format!("{rel}: {e}"))?))
        };
        let wheel = |rel: &str| WheelParams::from_toml_str(&read(rel)?).map_err(|e| format!("{rel}: {e}"));
        let def = Self {
            front_tire: tire(&params.front.tire)?,
            rear_tire: tire(&params.rear.tire)?,
            front_wheel: wheel(&params.front.wheel)?,
            rear_wheel: wheel(&params.rear.wheel)?,
            visual_model: params.visual.model.as_ref().map(|m| data_dir.join(m)),
            params,
        };
        for (front, name) in [(true, "front"), (false, "rear")] {
            def.axle_geometry(front).validate(front).map_err(|e| format!("{car_file}: {name}: {e}"))?;
        }
        def.check_steering_axis().map_err(|e| format!("{car_file}: {e}"))?;
        def.check_rack().map_err(|e| format!("{car_file}: steering: {e}"))?;
        Ok(def)
    }

    /// The rack, when the car steers through it: `rack_travel_per_rev`
    /// given and the front corners solved in 3D. None otherwise, also when
    /// a comparison run has dropped the hardpoints (`ratio` and
    /// `ackermann` steer it then).
    ///
    /// # Panics
    /// If the front linkage does not assemble (checked at load).
    pub fn rack(&self) -> Option<Rack> {
        let s = &self.params.steering;
        let travel = s.rack_travel_per_rev?;
        let k = self.axle_geometry(true).corner(true, true);
        if !k.is_spatial() {
            return None;
        }
        // Whichever way moves the wheels left for a left turn.
        let sign = k.pose(0.0).steer_per_rack.signum();
        Some(Rack { per_rad: sign * travel / std::f64::consts::TAU, lock: s.lock(), progressive: s.progressive.clone() })
    }

    /// The front road-wheel angles through the rack at steering-wheel
    /// angle `angle` [rad], the car at ride height, and their rates
    /// d(angle)/d(steering-wheel angle): [left, right]. None without a rack.
    pub fn rack_steer(&self, angle: f64) -> Option<[(f64, f64); 2]> {
        let rack = self.rack()?;
        let g = self.axle_geometry(true);
        Some([true, false].map(|left| {
            let pose = g.corner(true, left).pose_with_rack(0.0, rack.position(angle));
            (pose.steer, pose.steer_per_rack * rack.rate(angle))
        }))
    }

    /// What the rack gives in `[steering]`'s terms: the ratio on centre and
    /// the fraction of Ackermann at the lock. None without a rack.
    pub fn rack_values(&self) -> Option<(f64, f64)> {
        let rack = self.rack()?;
        let [(_, rate), _] = self.rack_steer(0.0)?;
        let [(inner, _), (outer, _)] = self.rack_steer(rack.lock)?;
        let g = &self.params.geometry;
        Some((1.0 / rate, ackermann_fraction(inner, outer, g.wheelbase, g.track_front)))
    }

    /// A car that steers through its rack must give `[steering]`'s ratio
    /// and Ackermann (they are the comparison runs' steering and the
    /// tools' gear), and its tie rods must follow the rack to the lock.
    pub(crate) fn check_rack(&self) -> Result<(), String> {
        let s = &self.params.steering;
        if let Some(k) = &s.stiffness {
            k.validate()?;
            if s.rack_travel_per_rev.is_none() && !k.is_rigid() {
                return Err("[steering.stiffness] needs rack_travel_per_rev: it yields along the rack".into());
            }
        }
        let Some(travel) = s.rack_travel_per_rev else { return Ok(()) };
        if travel.is_nan() || travel <= 0.0 {
            return Err("rack_travel_per_rev must be > 0".into());
        }
        let k = self.axle_geometry(true).corner(true, true);
        let Some(rack) = self.rack() else {
            return k.check_rack(0.0);
        };
        if k.pose(0.0).steer_per_rack.abs() < 1e-6 {
            return Err("the tie rods do not steer the wheels as the rack moves".into());
        }
        k.check_rack(rack.position(rack.lock).abs())?;
        let (ratio, ackermann) = self.rack_values().expect("a rack");
        if (ratio / s.ratio - 1.0).abs() <= 0.01 && (ackermann - s.ackermann).abs() <= 0.02 {
            return Ok(());
        }
        Err(format!(
            "the rack and tie rods give ratio = {ratio:.3} (on centre) and ackermann = {ackermann:.3} (at the lock); \
             [steering] must match (within 1 %, 0.02)"
        ))
    }

    /// The `[centre_diff]` front_ratio that turns both axles together at
    /// the same road speed: the front tire's effective rolling radius over
    /// the rear's, each at its static load.
    pub fn matched_front_ratio(&self) -> f64 {
        self.front_tire.effective_rolling_radius(self.static_load(true))
            / self.rear_tire.effective_rolling_radius(self.static_load(false))
    }

    /// Static vertical load on one tire of the axle [N].
    pub fn static_load(&self, front: bool) -> f64 {
        let m = &self.params.mass;
        m.mass * GRAVITY * if front { m.weight_front } else { 1.0 - m.weight_front } / 2.0
    }

    /// Each corner's [FL, FR, RL, RR] static load [N] with the set-up fuel
    /// load aboard (`[fuel] setup_l`, APE-220): what the springs' preloads
    /// carry at design ride height. Without one, [`Self::static_load`].
    pub fn setup_loads(&self) -> [f64; 4] {
        let p = &self.params;
        let base = [self.static_load(true), self.static_load(true), self.static_load(false), self.static_load(false)];
        let Some(f) = p.fuel.as_ref().filter(|f| f.setup_l > 0.0) else { return base };
        let kg = f.setup_l * f.density_kg_per_l;
        let r = p.fuel_position_at(kg).expect("a tank");
        // The fuel's weight shared between the axles by its lever, and
        // across each by its offset from the centreline.
        let (wb, wf) = (p.geometry.wheelbase, p.mass.weight_front);
        let front = (wb * wf + r.x) / wb;
        let corner = |i: usize| {
            let front_axle = i < 2;
            let track = if front_axle { p.geometry.track_front } else { p.geometry.track_rear };
            let side = 0.5 + (if i.is_multiple_of(2) { r.y } else { -r.y }) / track;
            base[i] + (if front_axle { front } else { 1.0 - front }) * side * kg * GRAVITY
        };
        std::array::from_fn(corner)
    }

    /// The axle's kinematics, with the linkage if the car file has one.
    pub fn axle_geometry(&self, front: bool) -> AxleGeometry {
        let p = &self.params;
        let (axle, track, tire) = if front {
            (&p.front, p.geometry.track_front, &self.front_tire)
        } else {
            (&p.rear, p.geometry.track_rear, &self.rear_tire)
        };
        let mut g = axle.geometry(track);
        let static_camber = axle.static_camber_deg.to_radians();
        let wheel_radius = tire.loaded_radius(self.static_load(front));
        g.linkage = axle.linkage.map(|l| {
            let (kpi_deg, scrub, caster_deg, trail) = if front {
                let s = &p.steering;
                (s.kpi_deg, s.scrub_radius, s.caster_deg, s.mechanical_trail)
            } else {
                (l.kpi_deg.unwrap_or(0.0), l.scrub_radius.unwrap_or(0.0), 0.0, 0.0)
            };
            LinkageGeometry {
                ball_joint_heights: l.ball_joint_heights,
                arm_lengths: l.arm_lengths,
                axis_inclination: kpi_deg.to_radians(),
                axis_offset: scrub,
                axis_caster: caster_deg.to_radians(),
                axis_trail: trail,
                static_camber,
                wheel_radius,
                // Car file: ahead, inboard, up; the wheel's frame: y outward.
                tie_rod: l.tie_rod.map(|t| TieRodGeometry {
                    outer: Vec3::new(t.outer[0], -t.outer[1], t.outer[2]),
                    inner: (t.inner[0], -t.inner[1]),
                }),
                pivot_sweep: l.sweep_deg.unwrap_or([0.0; 2]).map(f64::to_radians),
            }
        });
        // Given hardpoints: from the axle line on the centreline to the
        // design contact patch.
        g.hardpoints = axle.hardpoints.map(|h| {
            let at = |p: [f64; 3]| Vec3::new(p[0], p[1] - 0.5 * track, p[2]);
            let arm = |a: [[f64; 3]; 3]| Wishbone { front: at(a[0]), rear: at(a[1]), ball_joint: at(a[2]) };
            Hardpoints {
                lower: arm(h.lower),
                upper: arm(h.upper),
                tie_rod: h.tie_rod.map(at),
                static_camber,
                wheel_radius,
            }
        });
        g
    }

    /// Given front hardpoints must put the steering axis where `[steering]`
    /// says (the car turns the wheels about that).
    pub(crate) fn check_steering_axis(&self) -> Result<(), String> {
        let Some(h) = self.axle_geometry(true).hardpoints else { return Ok(()) };
        let s = &self.params.steering;
        let (caster, kpi, trail, scrub) = h.axis();
        let ok = (caster.to_degrees() - s.caster_deg).abs() <= 0.05
            && (kpi.to_degrees() - s.kpi_deg).abs() <= 0.05
            && (trail - s.mechanical_trail).abs() <= 5e-4
            && (scrub - s.scrub_radius).abs() <= 5e-4;
        if ok {
            return Ok(());
        }
        Err(format!(
            "front.hardpoints: the ball joints give caster_deg = {:.2}, kpi_deg = {:.2}, mechanical_trail = {:.4}, \
             scrub_radius = {:.4}; [steering] must match (within 0.05 deg, 0.5 mm)",
            caster.to_degrees(),
            kpi.to_degrees(),
            trail,
            scrub
        ))
    }
}

impl CarParams {
    pub fn drivetrain(&self) -> DrivetrainParams {
        DrivetrainParams {
            engine: self.engine.clone(),
            clutch: self.clutch.clone(),
            gearbox: self.gearbox.clone(),
            driveline: self.driveline.clone(),
            lsd: self.lsd.clone(),
            front_lsd: self.front_lsd.clone(),
            centre_diff: self.centre_diff.clone(),
        }
    }

    /// Driven axle(s).
    pub fn layout(&self) -> DriveLayout {
        self.driveline.layout
    }

    /// Where a full tank's centre of mass is relative to the reference
    /// point (the `[mass]` car's CG), body frame [m]; None without a tank.
    pub fn fuel_position(&self) -> Option<Vec3> {
        let f = self.fuel.as_ref()?;
        let front_axle = self.geometry.wheelbase * (1.0 - self.mass.weight_front);
        Some(Vec3::new(front_axle - f.from_front_axle, f.left, f.height - self.mass.cg_height))
    }

    /// Where the centre of the tank's floor is relative to the reference
    /// point, body frame [m]; None without a `[fuel.tank]` box.
    pub fn tank_floor(&self) -> Option<Vec3> {
        let f = self.fuel.as_ref()?;
        let t = f.tank.as_ref()?;
        Some(self.fuel_position()? - Vec3::new(0.0, 0.0, 0.5 * t.level(f.capacity_l)))
    }

    /// Where `fuel` kg at rest has its centre of mass relative to the
    /// reference point [m]: half its level over the tank's floor with a
    /// `[fuel.tank]` box, else the full tank's point.
    pub fn fuel_position_at(&self, fuel: f64) -> Option<Vec3> {
        let f = self.fuel.as_ref()?;
        match (&f.tank, self.tank_floor()) {
            (Some(t), Some(floor)) => Some(floor + Vec3::new(0.0, 0.0, 0.5 * t.level(fuel / f.density_kg_per_l))),
            _ => self.fuel_position(),
        }
    }

    /// The car's mass properties with `fuel` kg in the tank at rest (see
    /// [`Self::mass_properties_at`]).
    pub fn mass_properties(&self, fuel: f64) -> MassProperties {
        self.mass_properties_at(fuel, self.fuel_position_at(fuel).unwrap_or(Vec3::ZERO))
    }

    /// The car's mass properties with `fuel` kg in the tank, its centre of
    /// mass at `r` from the reference point: the `[mass]` car and a point
    /// mass `fuel` at `r`. The CG moves `fuel / (m + fuel)` of the way to
    /// it and each moment grows by the reduced mass `m fuel / (m + fuel)`
    /// times its squared distance from that axis (parallel axes for both
    /// bodies). With no fuel (or no tank) exactly the `[mass]` values.
    pub fn mass_properties_at(&self, fuel: f64, r: Vec3) -> MassProperties {
        let m = &self.mass;
        let inertia = Vec3::new(m.inertia[0], m.inertia[1], m.inertia[2]);
        match self.fuel.as_ref().map(|_| r) {
            Some(r) if fuel > 0.0 => {
                let total = m.mass + fuel;
                let reduced = m.mass * fuel / total;
                MassProperties {
                    mass: total,
                    cg: r * (fuel / total),
                    inertia: inertia + Vec3::new(r.y * r.y + r.z * r.z, r.x * r.x + r.z * r.z, r.x * r.x + r.y * r.y) * reduced,
                }
            }
            _ => MassProperties { mass: m.mass, cg: Vec3::ZERO, inertia },
        }
    }

    /// Fuel burned per joule of indicated work (the combustion's on the
    /// pistons: brake work plus the engine's friction and pumping) [kg/J];
    /// None without a tank. From the tank's BSFC at full throttle at peak
    /// power, where the indicated torque is the curve's plus the friction:
    /// isfc = bsfc T / (T + friction). One value for every speed and load
    /// (the Willans line).
    pub fn indicated_sfc(&self) -> Option<f64> {
        let f = self.fuel.as_ref()?;
        let d = self.drivetrain();
        let (lo, hi) = (d.engine.torque_curve[0][0], d.engine.torque_curve[d.engine.torque_curve.len() - 1][0]);
        let rpm = (0..=400)
            .map(|k| lo + (hi - lo) * f64::from(k) / 400.0)
            .max_by(|a, b| (a * d.full_throttle_torque(*a)).total_cmp(&(b * d.full_throttle_torque(*b))))
            .unwrap_or(hi);
        let torque = d.full_throttle_torque(rpm);
        // g/kWh -> kg/J: 1e-3 kg per 3.6e6 J.
        Some(f.bsfc_g_per_kwh / 3.6e9 * torque / (torque + d.friction_torque(rpm)))
    }

    /// Whether each wheel [FL, FR, RL, RR] is driven.
    pub fn driven_wheels(&self) -> [bool; 4] {
        self.driveline.layout.driven()
    }

    pub(crate) fn validate(&self) -> Result<(), String> {
        self.drivetrain().validate()?;
        self.steering.column.validate()?;
        if let Some(a) = &self.steering.assist {
            a.validate()?;
        }
        if let Some(p) = &self.steering.progressive {
            p.validate(self.steering.ratio)?;
        }
        self.brakes.validate()?;
        if let Some(t) = &self.traction_control {
            t.validate()?;
            if t.brake_gain > 0.0 && self.brakes.abs.is_none() {
                return Err("traction_control.brake_gain needs the hydraulic unit, [brakes.abs]".into());
            }
        }
        if let Some(e) = &self.stability_control {
            e.validate()?;
            if self.brakes.abs.is_none() {
                return Err("stability_control needs the hydraulic unit, [brakes.abs]".into());
            }
        }
        for (axle, name) in [(&self.front, "front"), (&self.rear, "rear")] {
            if let Some(b) = &axle.bump_stop {
                b.validate().map_err(|e| format!("{name}.{e}"))?;
            }
            if axle.droop_limit.is_some_and(|d| d.is_nan() || d <= 0.0) {
                return Err(format!("{name}.droop_limit must be > 0 (rebound travel, m)"));
            }
            if let Some(l) = &axle.linkage
                && name == "front"
                && (l.kpi_deg.is_some() || l.scrub_radius.is_some())
            {
                return Err("front.linkage: kpi_deg and scrub_radius come from [steering]".into());
            }
            if let Some(cv) = &axle.cv_joints {
                if name == "rear" {
                    return Err("rear.cv_joints: only a front axle's joints are modelled (their couple steers)".into());
                }
                cv.validate(self.geometry.track_front)?;
            }
            if axle.linkage.is_some_and(|l| l.sweep_deg.is_some() && l.tie_rod.is_none()) {
                return Err(format!("{name}.linkage: sweep_deg needs a tie_rod (the 3D linkage)"));
            }
            if let Some(c) = &axle.compliance {
                c.validate().map_err(|e| format!("{name}.{e}"))?;
            }
            if axle.linkage.is_some() && axle.hardpoints.is_some() {
                return Err(format!("{name}: give either [{name}.linkage] or [{name}.hardpoints], not both"));
            }
        }
        if let Some(map) = &self.aero.map {
            map.validate()?;
        }
        if let Some(plank) = &self.plank {
            plank.validate()?;
        }
        if let Some(f) = &self.fuel {
            let g = &self.geometry;
            let checks = [
                (f.capacity_l > 0.0, "fuel.capacity_l must be > 0"),
                (f.density_kg_per_l > 0.0 && f.density_kg_per_l < 2.0, "fuel.density_kg_per_l must be in (0, 2)"),
                (f.bsfc_g_per_kwh > 0.0, "fuel.bsfc_g_per_kwh must be > 0"),
                (f.height > 0.0 && f.height < 2.0, "fuel.height must be in (0, 2) m above the ground"),
                (
                    (-1.0..=g.wheelbase + 1.0).contains(&f.from_front_axle),
                    "fuel.from_front_axle must be within 1 m of the axles",
                ),
                (f.left.abs() < 0.5 * g.track_front.min(g.track_rear), "fuel.left must be inside the track"),
                ((0.0..=f.capacity_l).contains(&f.setup_l), "fuel.setup_l must be in [0, capacity_l]"),
                (f.refuel_l_per_s > 0.0, "fuel.refuel_l_per_s must be > 0"),
            ];
            if let Some((_, msg)) = checks.iter().find(|(ok, _)| !ok) {
                return Err((*msg).to_owned());
            }
            if let Some(t) = &f.tank {
                t.validate(f.capacity_l)?;
                if f.height - 0.5 * t.level(f.capacity_l) <= 0.0 {
                    return Err("fuel.tank: the floor (height less half a full tank's level) must be above the ground".into());
                }
            }
        }
        let m = &self.mass;
        let checks = [
            (m.mass > 0.0, "mass.mass must be > 0"),
            (m.cg_height > 0.0, "mass.cg_height must be > 0"),
            ((0.0..1.0).contains(&m.weight_front) && m.weight_front > 0.0, "mass.weight_front must be in (0, 1)"),
            (m.inertia.iter().all(|&i| i > 0.0), "mass.inertia must be > 0"),
            (self.geometry.wheelbase > 0.0, "geometry.wheelbase must be > 0"),
            (self.geometry.track_front > 0.0 && self.geometry.track_rear > 0.0, "tracks must be > 0"),
            (self.front.wheel_rate > 0.0 && self.rear.wheel_rate > 0.0, "wheel_rate must be > 0"),
            (
                self.front.unsprung_mass > 0.0 && self.rear.unsprung_mass > 0.0,
                "unsprung_mass must be > 0",
            ),
            (
                2.0 * (self.front.unsprung_mass + self.rear.unsprung_mass) < m.mass,
                "unsprung masses must be less than mass.mass",
            ),
            (
                self.front.fv_swing_arm_length > 0.0 && self.rear.fv_swing_arm_length > 0.0,
                "fv_swing_arm_length must be > 0",
            ),
            (
                self.front.sv_swing_arm_length > 0.0 && self.rear.sv_swing_arm_length > 0.0,
                "sv_swing_arm_length must be > 0",
            ),
            (self.steering.ratio > 0.0, "steering.ratio must be > 0"),
            ((0.0..=1.0).contains(&self.steering.ackermann), "steering.ackermann must be in [0, 1]"),
            (
                self.steering.caster_deg.abs() < 30.0 && self.steering.kpi_deg.abs() < 30.0,
                "steering.caster_deg and kpi_deg must be within +-30",
            ),
            (self.aero.drag_area >= 0.0, "aero.drag_area must be >= 0"),
            (
                self.aero.downforce_front >= 0.0 && self.aero.downforce_rear >= 0.0,
                "aero.downforce_front and downforce_rear must be >= 0 (no lift)",
            ),
            (self.aero.drag_height.is_none_or(|h| h >= 0.0), "aero.drag_height must be >= 0"),
            (self.robot.is_none_or(|r| r.pace_g > 0.0), "robot.pace_g must be > 0"),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err((*msg).to_owned()),
            None => Ok(()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FF1600: &str = include_str!("../../../data/cars/ff1600_placeholder.toml");

    /// `[front.cv_joints]` loads and is checked (APE-218); the rear's is
    /// refused, and the joints sit where `for_lengths` puts them.
    #[test]
    fn cv_joints_load_and_are_checked() {
        let parse = |extra: &str| toml::from_str::<CarParams>(&format!("{FF1600}\n{extra}")).map_err(|e| e.to_string()).and_then(|p| p.validate().map(|()| p));
        let ok = "[front.cv_joints]\ninner = [[0.0, 0.33, 0.30], [0.0, -0.03, 0.30]]\nouter_inboard = 0.03\n";
        let p = parse(ok).unwrap();
        let cv = p.front.cv_joints.unwrap();
        let lengths = cv.lengths(p.geometry.track_front, 0.26);
        assert!((lengths[0] - 0.40).abs() < 0.01 && (lengths[1] - 0.70).abs() < 0.01, "{lengths:?}");
        let built = CvJointParams::for_lengths([0.40, 0.70], p.geometry.track_front, 0.26, 0.04, 0.03);
        let back = built.lengths(p.geometry.track_front, 0.26);
        assert!((back[0] - 0.40).abs() < 1e-12 && (back[1] - 0.70).abs() < 1e-12, "{back:?}");
        assert!(parse(&ok.replace("front.", "rear.")).is_err());
        assert!(parse(&ok.replace("0.03\n", "0.5\n")).is_err());
        assert!(parse(&ok.replace("[0.0, 0.33, 0.30], [0.0, -0.03, 0.30]", "[0.0, -0.03, 0.30], [0.0, 0.33, 0.30]")).is_err());
    }
}
