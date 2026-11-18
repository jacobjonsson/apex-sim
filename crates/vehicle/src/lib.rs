//! Vehicle dynamics.
//!
//! Built bottom-up: the wheel (spin dynamics + transient tire), the drivetrain
//! (engine, clutch, gearbox, compliant driveline, differentials; rear-, front-
//! or all-wheel drive), the suspension kinematics, the
//! steering (kingpin geometry, column), then the
//! car (6-DOF chassis on four corners, each with its own unsprung mass), its
//! aero map and its brakes (pressure, pad friction and temperatures).
//! `validation` runs the standard manoeuvres against targets for the class.

pub mod aero;
pub mod aids;
pub mod brakes;
pub mod car;
pub mod contact;
pub mod drivetrain;
pub mod envelope;
pub mod fuel;
pub mod ground;
pub mod invariants;
pub mod model;
pub mod params;
pub mod provenance;
pub mod quarter_car;
pub mod steering;
pub mod suspension;
pub mod validation;
pub mod wheel;

pub use aids::{AidsOutput, DriverAids};
pub use brakes::{BrakeOutput, BrakeParams, BrakeTemperatures, PedalSensor};
pub use car::{AeroOutput, Car, CarOutput, CarState, Controls, CornerOutput, FuelTankOutput, WheelRef};
pub use model::{CarModel, ModelRef};
pub use ground::Ground;
pub use drivetrain::{CentreDiffParams, CompressionParams, DriveLayout, Drivetrain, DrivetrainOutput, DrivetrainParams, PerShaft};
pub use params::{CarDefinition, CarParams};
pub use quarter_car::Wheel;
pub use wheel::{TireModel, WheelInput, WheelOutput, WheelParams, WheelState};

/// Standard gravity [m/s^2].
pub const GRAVITY: f64 = 9.81;
