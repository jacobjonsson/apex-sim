//! Vehicle dynamics.
//!
//! Built bottom-up: the wheel (spin dynamics + transient tire) first, then
//! the chassis, suspension and drivetrain on top of it.

pub mod quarter_car;
pub mod wheel;

pub use wheel::{Wheel, WheelInput, WheelOutput, WheelParams};
