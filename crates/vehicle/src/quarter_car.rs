//! Quarter car: one wheel carrying a point mass in straight-line motion.
//!
//! A test fixture, not part of the vehicle model. It isolates longitudinal
//! wheel and tire behaviour (launches, lock-ups, rolling) before the full
//! chassis exists. Also [`Wheel`]: one wheel with its own tire, for the
//! rigs and tests that step a wheel alone.

use crate::wheel::{TireModel, WheelInput, WheelOutput, WheelParams, WheelState};
use apex_tire::{Ambient, BrushState, ThermalState, Tire};
use std::sync::Arc;

pub use crate::GRAVITY;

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

/// A wheel with its own tire and parameters: [`WheelState`] stepped alone,
/// for the tire rig, the quarter car and the wheel's tests. The car keeps
/// its four wheels' states apart from their tires (APE-392); this bundles
/// them for a wheel on its own.
#[derive(Debug, Clone)]
pub struct Wheel {
    tire: Arc<Tire>,
    params: WheelParams,
    state: WheelState,
}

impl Wheel {
    /// A wheel at rest with a warm tire (`Thermal::warm`: grip factor 1).
    pub fn new(tire: Arc<Tire>, params: WheelParams) -> Self {
        let state = WheelState::new(&tire);
        Self { tire, params, state }
    }

    pub fn state(&self) -> &WheelState {
        &self.state
    }

    pub fn tire(&self) -> &Tire {
        &self.tire
    }

    pub fn tire_model(&self) -> TireModel {
        self.state.tire_model()
    }

    /// See [`WheelState::set_tire_model`].
    pub fn set_tire_model(&mut self, model: TireModel) -> Result<(), String> {
        self.state.set_tire_model(&self.tire, model)
    }

    pub fn brush_state(&self) -> &BrushState {
        self.state.brush_state()
    }

    pub fn thermal(&self) -> &ThermalState {
        self.state.thermal()
    }

    pub fn set_thermal(&mut self, state: ThermalState) {
        self.state.set_thermal(state);
    }

    pub fn ambient(&self) -> &Ambient {
        self.state.ambient()
    }

    pub fn set_ambient(&mut self, ambient: Ambient) {
        self.state.set_ambient(ambient);
    }

    pub fn set_thermal_grip(&mut self, on: bool) {
        self.state.set_thermal_grip(on);
    }

    pub fn thermal_grip_enabled(&self) -> bool {
        self.state.thermal_grip_enabled()
    }

    /// Gauge inflation pressure [Pa].
    pub fn pressure(&self) -> f64 {
        self.state.pressure(&self.tire)
    }

    /// See [`WheelState::thermal_grip`].
    pub fn thermal_grip(&self) -> f64 {
        self.state.thermal_grip(&self.tire)
    }

    pub fn omega(&self) -> f64 {
        self.state.omega()
    }

    pub fn set_omega(&mut self, omega: f64) {
        self.state.set_omega(omega);
    }

    /// See [`WheelState::set_rolling`].
    pub fn set_rolling(&mut self, vx: f64, fz: f64) {
        self.state.set_rolling(&self.tire, vx, fz);
    }

    /// See [`WheelState::update_contact`].
    pub fn update_contact(&mut self, input: &WheelInput, dt: f64) -> WheelOutput {
        self.state.update_contact(&self.tire, &self.params, input, dt)
    }

    /// See [`WheelState::integrate_spin`].
    pub fn integrate_spin(&mut self, out: &WheelOutput, fz: f64, drive_torque: f64, brake_torque: f64, dt: f64) -> f64 {
        self.state.integrate_spin(self.params.inertia, out, fz, drive_torque, brake_torque, dt)
    }

    pub fn inertia(&self) -> f64 {
        self.params.inertia
    }

    /// Contact then spin, for a wheel with no driveline coupling.
    pub fn step(&mut self, input: &WheelInput, dt: f64) -> WheelOutput {
        self.state.step(&self.tire, &self.params, input, dt)
    }
}
