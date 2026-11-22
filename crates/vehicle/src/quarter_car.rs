use crate::wheel::{TireModel, WheelInput, WheelOutput, WheelParams, Wheels};
use apex_tire::{Ambient, BrushState, ThermalState, Tire};
use std::sync::Arc;

pub use crate::GRAVITY;

#[derive(Debug, Clone)]
pub struct QuarterCar {
    pub wheel: Wheel,
    pub mass: f64,
    pub vx: f64,
}

impl QuarterCar {
    pub fn new(mut wheel: Wheel, mass: f64, vx: f64) -> Self {
        wheel.set_rolling(vx, mass * GRAVITY);
        Self { wheel, mass, vx }
    }

    pub fn fz(&self) -> f64 {
        self.mass * GRAVITY
    }

    pub fn step(&mut self, drive_torque: f64, brake_torque: f64, dt: f64) -> WheelOutput {
        let input = WheelInput { fz: self.fz(), vx: self.vx, drive_torque, brake_torque, ..Default::default() };
        let out = self.wheel.step(&input, dt);
        self.vx += out.forces.fx / self.mass * dt;
        out
    }
}

#[derive(Debug, Clone)]
pub struct Wheel {
    tire: Arc<Tire>,
    params: WheelParams,
    state: Wheels<1>,
}

impl Wheel {
    pub fn new(tire: Arc<Tire>, params: WheelParams) -> Self {
        let state = Wheels::new([&*tire]);
        Self { tire, params, state }
    }

    pub fn tire(&self) -> &Tire {
        &self.tire
    }

    pub fn tire_model(&self) -> TireModel {
        self.state.tire_model(0)
    }

    pub fn set_tire_model(&mut self, model: TireModel) -> Result<(), String> {
        self.state.set_tire_model(0, &self.tire, model)
    }

    pub fn brush_state(&self) -> &BrushState {
        self.state.brush_state(0)
    }

    pub fn thermal(&self) -> &ThermalState {
        self.state.thermal(0)
    }

    pub fn set_thermal(&mut self, state: ThermalState) {
        self.state.set_thermal(0, state);
    }

    pub fn ambient(&self) -> &Ambient {
        self.state.ambient(0)
    }

    pub fn set_ambient(&mut self, ambient: Ambient) {
        self.state.set_ambient(0, ambient);
    }

    pub fn set_thermal_grip(&mut self, on: bool) {
        self.state.set_thermal_grip(0, on);
    }

    pub fn thermal_grip_enabled(&self) -> bool {
        self.state.thermal_grip_enabled(0)
    }

    pub fn pressure(&self) -> f64 {
        self.state.pressure(0, &self.tire)
    }

    pub fn thermal_grip(&self) -> f64 {
        self.state.thermal_grip(0, &self.tire)
    }

    pub fn omega(&self) -> f64 {
        self.state.omega(0)
    }

    pub fn set_omega(&mut self, omega: f64) {
        self.state.set_omega(0, omega);
    }

    pub fn set_rolling(&mut self, vx: f64, fz: f64) {
        self.state.set_rolling(0, &self.tire, vx, fz);
    }

    pub fn update_contact(&mut self, input: &WheelInput, dt: f64) -> WheelOutput {
        self.state.update_contact(0, &self.tire, &self.params, input, dt)
    }

    pub fn integrate_spin(&mut self, out: &WheelOutput, fz: f64, drive_torque: f64, brake_torque: f64, dt: f64) -> f64 {
        self.state.integrate_spin(0, self.params.inertia, out, fz, drive_torque, brake_torque, dt)
    }

    pub fn inertia(&self) -> f64 {
        self.params.inertia
    }

    pub fn step(&mut self, input: &WheelInput, dt: f64) -> WheelOutput {
        self.state.step(0, &self.tire, &self.params, input, dt)
    }
}
