//! A wheel: spin dynamics coupled to the tire through a transient slip model.
//!
//! # Transient slip: carcass deflection
//!
//! The textbook slip ratio `(omega * r - v) / |v|` is singular at standstill.
//! Instead, the contact patch is connected to the rim by a spring (the
//! carcass). Slip *velocity* deflects it, and rolling relaxes it:
//!
//! ```text
//!   du/dt = Vsx - |vx| / sigma_x * u        kappa'     = u / sigma_x
//!   dv/dt = -vy - |vx| / sigma_y * v        tan alpha' = v / sigma_y
//! ```
//!
//! At speed this reproduces the relaxation-length lag (steady state gives
//! back the textbook slip). At standstill the deflection simply integrates
//! slip velocity, so the tire acts as a spring that holds the car still
//! instead of a singular division. Relaxation lengths come from the tire
//! (slip stiffness / carcass stiffness), so they vary with load.
//!
//! The deflection ODEs are linear with constant coefficients over a step, so
//! they are integrated exactly (stable at any step size). Below
//! `low_speed_threshold` carcass damping (on the deflection rate) fades in to
//! kill the undamped spring oscillation that would otherwise ring at
//! standstill. Deflections are capped where the patch is fully sliding.
//!
//! # Spin dynamics and brakes
//!
//! `I domega/dt = T_drive - Fx * R_loaded - T_rolling - T_brake`. The brake
//! is Coulomb friction, applied as an implicit clamp: if the brake can stop
//! the wheel within this step, the wheel is held at exactly zero. That gives
//! clean lock-up and a chatter-free held wheel at any step size.
//!
//! The update is semi-implicit: deflection and forces from the current
//! state, then spin from those forces. The fastest mode (spin inertia on the
//! carcass spring, ~30 Hz for a 13" wheel) is stable well below 360 Hz.

use apex_tire::{Tire, TireForces, TireInput};
use serde::Deserialize;
use std::f64::consts::PI;
use std::sync::Arc;

/// Slip velocity [m/s] over which rolling resistance fades in around
/// zero wheel speed (avoids a sign discontinuity at rest).
const ROLLING_RESISTANCE_SMOOTHING: f64 = 0.1;

/// Transient slip caps: far past the force peak, where the contact patch is
/// fully sliding. Known simplification: in deep wheelspin (true kappa > 1.5)
/// the force is evaluated at 1.5, a few percent off the MF sliding value.
const MAX_SLIP_RATIO: f64 = 1.5;
const MAX_SLIP_ANGLE: f64 = 80.0 * PI / 180.0;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WheelParams {
    /// Spin inertia of wheel, tire, hub and brake disc [kg m^2]. For driven
    /// wheels the driveline adds to this once the drivetrain exists.
    pub inertia: f64,
    /// Longitudinal low-speed carcass damping [N s/m].
    pub low_speed_damping_x: f64,
    /// Lateral low-speed carcass damping [N s/m].
    pub low_speed_damping_y: f64,
    /// Speed [m/s] above which low-speed damping is fully faded out.
    pub low_speed_threshold: f64,
}

impl WheelParams {
    pub fn from_toml_str(s: &str) -> Result<Self, String> {
        let p: Self = toml::from_str(s).map_err(|e| format!("wheel parameter file: {e}"))?;
        if p.inertia <= 0.0 {
            return Err("inertia must be > 0".into());
        }
        if p.low_speed_damping_x < 0.0 || p.low_speed_damping_y < 0.0 || p.low_speed_threshold <= 0.0 {
            return Err("low-speed damping must be >= 0 and threshold > 0".into());
        }
        Ok(p)
    }
}

/// Per-step inputs, in the wheel frame (x along the wheel heading, y left).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct WheelInput {
    /// Vertical load [N].
    pub fz: f64,
    /// Wheel-centre velocity along the wheel heading [m/s].
    pub vx: f64,
    /// Wheel-centre velocity sideways [m/s].
    pub vy: f64,
    /// Inclination angle [rad].
    pub camber: f64,
    /// Drive torque on the wheel [N m] (positive accelerates forward rolling).
    pub drive_torque: f64,
    /// Brake torque capacity [N m], >= 0. Always opposes rotation.
    pub brake_torque: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct WheelOutput {
    /// Contact-patch forces on the vehicle, wheel frame.
    pub forces: TireForces,
    /// Transient slip ratio kappa' fed to the force model.
    pub slip_ratio: f64,
    /// Transient slip angle alpha' fed to the force model [rad].
    pub slip_angle: f64,
    pub loaded_radius: f64,
    pub effective_radius: f64,
}

#[derive(Debug, Clone)]
pub struct Wheel {
    tire: Arc<Tire>,
    params: WheelParams,
    /// Spin rate [rad/s], positive = forward rolling.
    omega: f64,
    /// Longitudinal carcass deflection [m].
    deflection_x: f64,
    /// Lateral carcass deflection [m].
    deflection_y: f64,
}

impl Wheel {
    pub fn new(tire: Arc<Tire>, params: WheelParams) -> Self {
        Self { tire, params, omega: 0.0, deflection_x: 0.0, deflection_y: 0.0 }
    }

    pub fn tire(&self) -> &Tire {
        &self.tire
    }

    pub fn omega(&self) -> f64 {
        self.omega
    }

    pub fn set_omega(&mut self, omega: f64) {
        self.omega = omega;
    }

    /// Set the wheel free-rolling at `vx` under load `fz` with a relaxed carcass.
    pub fn set_rolling(&mut self, vx: f64, fz: f64) {
        self.omega = vx / self.tire.effective_rolling_radius(fz);
        self.deflection_x = 0.0;
        self.deflection_y = 0.0;
    }

    pub fn step(&mut self, input: &WheelInput, dt: f64) -> WheelOutput {
        let tire = &*self.tire;
        let p = &self.params;
        let fz = input.fz.max(0.0);
        let r_loaded = tire.loaded_radius(fz);
        let r_eff = tire.effective_rolling_radius(fz);
        let speed = input.vx.abs();
        let slip_velocity_x = self.omega * r_eff - input.vx;

        let mut out = WheelOutput { loaded_radius: r_loaded, effective_radius: r_eff, ..Default::default() };

        if fz > 0.0 {
            let sigma_x = tire.relaxation_length_x(fz);
            let sigma_y = tire.relaxation_length_y(fz, input.camber);
            let (ux0, uy0) = (self.deflection_x, self.deflection_y);
            // Past the caps the contact patch is sliding: the carcass can't
            // wind up further, so it can't unwind later either.
            let cap_x = MAX_SLIP_RATIO * sigma_x;
            let cap_y = MAX_SLIP_ANGLE.tan() * sigma_y;
            self.deflection_x = relax(ux0, slip_velocity_x, speed / sigma_x, dt).clamp(-cap_x, cap_x);
            self.deflection_y = relax(uy0, -input.vy, speed / sigma_y, dt).clamp(-cap_y, cap_y);

            out.slip_ratio = self.deflection_x / sigma_x;
            out.slip_angle = (self.deflection_y / sigma_y).atan();
            let mut f = tire.mf.forces(&TireInput {
                fz,
                slip_angle: out.slip_angle,
                slip_ratio: out.slip_ratio,
                camber: input.camber,
            });

            // Carcass damping acts on the deflection *rate* (a damper in
            // parallel with the carcass spring): it vanishes once the patch
            // slides, and can never push past the friction limit.
            let w = low_speed_weight(speed, p.low_speed_threshold);
            f.fx += p.low_speed_damping_x * (self.deflection_x - ux0) / dt * w;
            f.fy += p.low_speed_damping_y * (self.deflection_y - uy0) / dt * w;
            let peak_x = tire.mf.peak_longitudinal(fz, input.camber);
            let peak_y = tire.mf.peak_lateral(fz, input.camber);
            f.fx = f.fx.clamp(-peak_x, peak_x);
            f.fy = f.fy.clamp(-peak_y, peak_y);
            out.forces = f;
        } else {
            // Airborne: the carcass springs back, no contact forces.
            self.deflection_x = 0.0;
            self.deflection_y = 0.0;
        }

        let rolling = tire.structure.rolling_resistance
            * fz
            * r_loaded
            * (self.omega * r_eff / ROLLING_RESISTANCE_SMOOTHING).tanh();
        let free_torque = input.drive_torque - out.forces.fx * r_loaded - rolling;
        let omega_free = self.omega + free_torque * dt / p.inertia;
        let brake_dw = input.brake_torque.max(0.0) * dt / p.inertia;
        self.omega = if omega_free.abs() <= brake_dw { 0.0 } else { omega_free - brake_dw * omega_free.signum() };

        out
    }
}

/// Exact step of `dx/dt = source - rate * x` over `dt` (rate >= 0).
fn relax(x: f64, source: f64, rate: f64, dt: f64) -> f64 {
    let a = rate * dt;
    if a < 1e-12 {
        x + source * dt
    } else {
        let decay = (-a).exp();
        x * decay + source * (-(-a).exp_m1()) / rate
    }
}

/// 1 at standstill, fading smoothly (half-cosine) to 0 at `threshold`.
fn low_speed_weight(speed: f64, threshold: f64) -> f64 {
    if speed >= threshold { 0.0 } else { 0.5 * (1.0 + (PI * speed / threshold).cos()) }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quarter_car::QuarterCar;

    const TIRE: &str = include_str!("../../../data/tires/ff1600_front_placeholder.toml");
    const WHEEL: &str = include_str!("../../../data/wheels/ff1600_front_placeholder.toml");
    const CORNER_MASS: f64 = 140.0; // kg, FF1600 with driver / 4

    fn car(vx: f64) -> QuarterCar {
        let tire = Arc::new(Tire::from_toml_str(TIRE).unwrap());
        let wheel = Wheel::new(tire, WheelParams::from_toml_str(WHEEL).unwrap());
        QuarterCar::new(wheel, CORNER_MASS, vx)
    }

    #[test]
    fn relax_is_exact_and_handles_zero_rate() {
        // Steady state of dx/dt = s - r x is s / r.
        let mut x = 0.0;
        for _ in 0..10_000 {
            x = relax(x, 3.0, 50.0, 1e-3);
        }
        assert!((x - 3.0 / 50.0).abs() < 1e-12);
        assert_eq!(relax(1.0, 2.0, 0.0, 0.5), 2.0);
    }

    #[test]
    fn free_rolling_stays_rolling() {
        let mut c = car(30.0);
        let dt = 1e-3;
        let mut last = WheelOutput::default();
        for _ in 0..3000 {
            last = c.step(0.0, 0.0, dt);
        }
        assert!(last.slip_ratio.abs() < 2e-3, "slip ratio {}", last.slip_ratio);
        // Rolling resistance only: ~crr * g deceleration.
        let lost = 30.0 - c.vx;
        assert!((0.2..0.5).contains(&lost), "lost {lost} m/s in 3 s");
    }

    #[test]
    fn standstill_is_quiet() {
        let mut c = car(0.0);
        for _ in 0..5000 {
            let out = c.step(0.0, 0.0, 1e-3);
            assert!(out.forces.fx.is_finite());
        }
        assert!(c.vx.abs() < 1e-9 && c.wheel.omega().abs() < 1e-9);
    }

    #[test]
    fn locked_wheel_braking_slides_stops_and_settles() {
        let mut c = car(20.0);
        let dt = 1e-3;
        let mu_slide = c.wheel.tire().mf.pure_longitudinal(c.fz(), -1.0, 0.0).abs() / c.fz();

        let mut t = 0.0;
        let mut locked_at = None;
        let mut v_half = None;
        while c.vx > 0.01 && t < 10.0 {
            c.step(0.0, 5000.0, dt);
            t += dt;
            if locked_at.is_none() && c.wheel.omega() == 0.0 {
                locked_at = Some(t);
            }
            if v_half.is_none() && t >= 0.5 {
                v_half = Some((t, c.vx));
            }
        }
        let locked_at = locked_at.expect("wheel must lock");
        assert!(locked_at < 0.1, "locked after {locked_at} s");

        // Sliding deceleration from 0.5 s to the stop matches the tire's
        // locked-wheel friction (inexact only through the low-speed blend).
        let (t0, v0) = v_half.unwrap();
        let decel = v0 / (t - t0) / 9.81;
        assert!((decel / mu_slide - 1.0).abs() < 0.03, "decel {decel} g vs mu {mu_slide}");

        // Then it stays stopped: the carcass spring holds it, damped.
        let mut max_v: f64 = 0.0;
        for i in 0..2000 {
            c.step(0.0, 5000.0, dt);
            if i >= 1000 {
                max_v = max_v.max(c.vx.abs());
            }
        }
        assert!(max_v < 0.01, "still moving {max_v} m/s after stopping");
        assert_eq!(c.wheel.omega(), 0.0);
    }

    #[test]
    fn excess_drive_torque_spins_the_wheel() {
        let mut c = car(0.0);
        let dt = 1e-3;
        let mu_peak = c.wheel.tire().mf.longitudinal.pdx1 * 1.05; // load sensitivity slack
        let mut last = WheelOutput::default();
        for _ in 0..2000 {
            let v0 = c.vx;
            last = c.step(800.0, 0.0, dt);
            let accel_g = (c.vx - v0) / dt / 9.81;
            assert!(accel_g <= mu_peak, "accel {accel_g} g exceeds grip");
        }
        assert!(last.slip_ratio > 0.2, "slip ratio {} should be in wheelspin", last.slip_ratio);
        assert!(c.vx > 5.0, "car should still be accelerating, at {} m/s", c.vx);
    }

    #[test]
    fn stopping_is_step_size_independent() {
        let stop = |rate: f64| {
            let mut c = car(20.0);
            let dt = 1.0 / rate;
            let (mut x, mut t) = (0.0, 0.0);
            while c.vx > 0.01 && t < 10.0 {
                c.step(0.0, 5000.0, dt);
                x += c.vx * dt;
                t += dt;
            }
            x
        };
        let (a, b) = (stop(360.0), stop(1000.0));
        assert!((a / b - 1.0).abs() < 0.01, "360 Hz {a} m vs 1 kHz {b} m");
    }

    #[test]
    fn lateral_slip_relaxes_over_sigma_y() {
        let mut c = car(30.0);
        let fz = c.fz();
        let sigma_y = c.wheel.tire().relaxation_length_y(fz, 0.0);
        let target = 2.0_f64.to_radians();
        let vy = -30.0 * target.tan();
        let dt = 1e-4;
        let mut t = 0.0;
        loop {
            let out = c.wheel.step(&WheelInput { fz, vx: 30.0, vy, ..Default::default() }, dt);
            t += dt;
            if out.slip_angle.tan() >= (1.0 - (-1.0f64).exp()) * target.tan() {
                break;
            }
        }
        let expected = sigma_y / 30.0;
        assert!((t / expected - 1.0).abs() < 0.01, "63% after {t} s, expected {expected} s");
    }
}
