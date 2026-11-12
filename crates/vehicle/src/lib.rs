//! Vehicle dynamics.
//!
//! Built bottom-up: the wheel (spin dynamics + transient tire), the drivetrain
//! (engine, clutch, gearbox, open diff), then the car (6-DOF chassis on four
//! corners). Suspension kinematics come next.

pub mod car;
pub mod drivetrain;
pub mod params;
pub mod quarter_car;
pub mod wheel;

pub use car::{Car, CarOutput, Controls, CornerOutput};
pub use drivetrain::{Drivetrain, DrivetrainOutput, DrivetrainParams};
pub use params::{CarDefinition, CarParams};
pub use wheel::{Wheel, WheelInput, WheelOutput, WheelParams};

/// Standard gravity [m/s^2].
pub const GRAVITY: f64 = 9.81;
