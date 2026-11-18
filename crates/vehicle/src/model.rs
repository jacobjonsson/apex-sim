//! The car's parameters, apart from its state (APE-392).
//!
//! [`CarModel`] is the car file and everything the car derives from it
//! once, at load: each corner's geometry and rates, the tires' envelopes,
//! the drivetrain's parameters, the rack and the steering's compliance,
//! the driver aids' tables.
//! The step reads it and never writes it; every clone of a car shares one
//! through a [`ModelRef`]. What the step writes is `crate::car::CarState`:
//! plain fixed-size data (docs/ARCHITECTURE.md, rule 2).
//!
//! Load-time code: the `Arc` lives here, set when the car is made. The
//! step only borrows through it, never clones it.

use crate::GRAVITY;
use crate::aids::AidsParams;
use crate::drivetrain::DrivetrainParams;
use crate::envelope::TireEnvelope;
use crate::params::CarDefinition;
use crate::steering::{HalfShaft, KingpinGeometry, Rack};
use crate::suspension::{BumpStop, Compliance, CornerKinematics, DroopLimit};
use crate::wheel::WheelParams;
use apex_core::math::Vec3;
use apex_tire::Tire;
use std::sync::Arc;

/// One corner's suspension and tire as built: what does not change as the
/// car drives.
#[derive(Debug, Clone, Copy)]
pub(crate) struct CornerParams {
    /// Contact patch in body coordinates at design ride height.
    pub anchor: Vec3,
    pub left: bool,
    pub kinematics: CornerKinematics,
    pub bump_stop: Option<BumpStop>,
    pub droop_limit: Option<DroopLimit>,
    /// Static vertical load on the tire [N].
    pub static_load: f64,
    /// Spring force at zero travel [N]: static load less unsprung weight.
    pub preload: f64,
    pub wheel_rate: f64,
    pub tire_rate: f64,
    pub unsprung_mass: f64,
    pub bump: f64,
    pub rebound: f64,
    pub anti_roll: f64,
    /// Static ISO inclination relative to the body [rad].
    pub camber: f64,
    /// Static toe as an ISO steer angle [rad] (positive turns the wheel's
    /// front to the left): toe-in is negative on the left, positive on
    /// the right (APE-381).
    pub toe: f64,
    /// Loaded radius at static load [m].
    pub radius: f64,
    /// Steering geometry at ride height (front corners).
    pub kingpin: Option<KingpinGeometry>,
    /// A driven front's half-shaft through CV joints, its inner joint
    /// relative to `anchor` (APE-218).
    pub shaft: Option<HalfShaft>,
    /// Compliance steer and camber (APE-237); None = rigid.
    pub compliance: Option<Compliance>,
}

/// The car's parameters: read-only, shared by every clone of the car.
#[derive(Debug)]
pub struct CarModel {
    pub(crate) def: CarDefinition,
    pub(crate) corners: [CornerParams; 4],
    /// Each tire's enveloping cams, at its static load.
    pub(crate) envelopes: [TireEnvelope; 4],
    pub(crate) drivetrain: DrivetrainParams,
    /// The rack the front wheels are steered through (APE-223); None:
    /// `[steering] ratio` and `ackermann` steer them.
    pub(crate) rack: Option<Rack>,
    /// The steering's compliance along the rack [m/N] (APE-252): the part
    /// both wheels share (column and rack mounts) and each tie rod's.
    /// None: rigid (also without a rack).
    pub(crate) steer_compliance: Option<(f64, f64)>,
    /// The column's part of `steer_compliance`'s shared one [m/N]: with
    /// power steering it twists under the driver's torque only.
    pub(crate) column_compliance: f64,
    /// Each wheel's rolling radius at its static load [m]: what the aids'
    /// wheel-speed sensors are calibrated with.
    pub(crate) sensor_radius: [f64; 4],
    /// Fuel per joule of indicated work [kg/J] (0 without a tank).
    pub(crate) isfc: f64,
    /// The driver aids' tables, ABS, traction control and ESC (APE-264,
    /// APE-399); None for a car file without any.
    pub(crate) aids: Option<AidsParams>,
}

impl CarModel {
    /// Derive everything the step needs from the car file, once.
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
            let toe = axle.static_toe_deg.to_radians() * if left { -1.0 } else { 1.0 };
            let radius = tire.loaded_radius(static_load);
            let kingpin = front.then(|| p.steering.kingpin());
            // Driven fronts through CV joints: the inner joint from the
            // axle line and the centreline to the design contact patch.
            let shaft = axle.cv_joints.filter(|_| front && p.layout().drives(0)).map(|cv| {
                let [jx, jy, jz] = cv.inner[usize::from(!left)];
                HalfShaft { inner: Vec3::new(jx, jy - y, jz), outer_inboard: cv.outer_inboard }
            });
            CornerParams {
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
                toe,
                radius,
                kingpin,
                shaft,
                compliance: axle.compliance.filter(|c| !c.is_zero()),
            }
        };
        let corners = [corner(true, true), corner(true, false), corner(false, true), corner(false, false)];
        let envelopes = std::array::from_fn(|i| {
            let tire = if i < 2 { &def.front_tire } else { &def.rear_tire };
            TireEnvelope::for_tire(tire, corners[i].static_load)
        });
        let rack = def.rack();
        Self {
            corners,
            envelopes,
            drivetrain: p.drivetrain(),
            steer_compliance: rack.as_ref().zip(p.steering.stiffness.filter(|k| !k.is_rigid())).map(|(r, k)| k.compliance(r.per_rad)),
            column_compliance: rack.as_ref().zip(p.steering.stiffness).map_or(0.0, |(r, k)| k.column_compliance(r.per_rad)),
            rack,
            sensor_radius: std::array::from_fn(|i| {
                if i < 2 { def.front_tire.effective_rolling_radius(def.static_load(true)) } else { def.rear_tire.effective_rolling_radius(def.static_load(false)) }
            }),
            isfc: p.indicated_sfc().unwrap_or(0.0),
            aids: AidsParams::new(p.brakes.abs, p.traction_control, p.stability_control),
            def,
        }
    }

    pub fn definition(&self) -> &CarDefinition {
        &self.def
    }

    /// The drivetrain's parameters (engine, clutch, gearbox, driveline).
    pub fn drivetrain(&self) -> &DrivetrainParams {
        &self.drivetrain
    }

    /// Wheel `i`'s tire [FL, FR, RL, RR].
    pub fn tire(&self, i: usize) -> &Tire {
        if i < 2 { &self.def.front_tire } else { &self.def.rear_tire }
    }

    /// Wheel `i`'s spin inertia and carcass damping.
    pub fn wheel_params(&self, i: usize) -> &WheelParams {
        if i < 2 { &self.def.front_wheel } else { &self.def.rear_wheel }
    }
}

/// A shared, read-only [`CarModel`]: cloning it shares the model (an
/// `Arc`, counted once per clone of the car, never per step).
#[derive(Debug, Clone)]
pub struct ModelRef(Arc<CarModel>);

impl ModelRef {
    pub fn new(model: CarModel) -> Self {
        Self(Arc::new(model))
    }
}

impl std::ops::Deref for ModelRef {
    type Target = CarModel;

    fn deref(&self) -> &CarModel {
        &self.0
    }
}
