#![deny(clippy::disallowed_methods)]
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
pub mod manoeuvre;
pub mod model;
pub mod params;
pub mod provenance;
pub mod quarter_car;
pub mod rollover;
pub mod steering;
pub mod suspension;
pub mod validation;
pub mod wheel;

pub use aids::{AidsOutput, DriverAids};
pub use brakes::{BrakeOutput, BrakeParams, BrakeTemperatures, PedalSensor};
pub use car::{AeroOutput, Car, CarOutput, CarState, Controls, CornerOutput, FuelTankOutput, WheelRef};
pub use model::{CarModel, ModelRef};
pub use ground::Ground;
pub use drivetrain::{CentreDiffParams, CompressionParams, DriveLayout, Drivetrain, DrivetrainOutput, DrivetrainParams, PerShaft, ShiftMode, TurboParams, TurboState};
pub use params::{CarDefinition, CarParams};
pub use quarter_car::Wheel;
pub use wheel::{TireModel, WheelInput, WheelOutput, WheelParams, Wheels};

pub const GRAVITY: f64 = 9.81;
