//! Quarter car: one wheel carrying a point mass in straight-line motion.
//!
//! A test fixture, not part of the vehicle model. It isolates longitudinal
//! wheel and tire behaviour (launches, lock-ups, rolling) before the full
//! chassis exists.

use crate::wheel::{Wheel, WheelInput, WheelOutput};

pub const GRAVITY: f64 = 9.81;

#[derive(Debug, Clone)]
pub struct QuarterCar {
    pub wheel: Wheel,
    /// Mass carried by the wheel [kg].
    pub mass: f64,
    /// Forward speed [m/s].
    pub vx: f64,
}

impl QuarterCar {
    /// Starts free rolling at `vx`.
    pub fn new(mut wheel: Wheel, mass: f64, vx: f64) -> Self {
        wheel.set_rolling(vx, mass * GRAVITY);
        Self { wheel, mass, vx }
    }

    pub fn fz(&self) -> f64 {
        self.mass * GRAVITY
    }

    /// Advance by `dt` with the given drive torque and brake torque capacity.
    pub fn step(&mut self, drive_torque: f64, brake_torque: f64, dt: f64) -> WheelOutput {
        let input = WheelInput { fz: self.fz(), vx: self.vx, drive_torque, brake_torque, ..Default::default() };
        let out = self.wheel.step(&input, dt);
        self.vx += out.forces.fx / self.mass * dt;
        out
    }
}
