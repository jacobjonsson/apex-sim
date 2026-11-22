//! A road car's driver aids (APE-264): the anti-lock brakes (ABS), traction
//! control (ASR) and stability control (ESC), as a control unit sampling
//! its sensors at a fixed rate and a hydraulic modulator with valves and a
//! pump that can only move the pressure so fast. None of them is an ideal
//! slip controller: the wheels cycle round the tire's peak, as a real
//! system's do.
//!
//! # The hydraulic unit (`[brakes.abs]`)
//!
//! Between the master cylinder and each caliper an inlet valve (normally
//! open) and an outlet valve (normally closed, to a low-pressure
//! accumulator the return pump empties). With both at rest the wheel has
//! the driver's pressure. The controller can
//!
//! - **hold**: close the inlet, the wheel keeps its pressure;
//! - **dump**: open the outlet, the pressure falls at `dump_bar_per_s`;
//! - **build**: open the inlet again, the pressure rises towards the
//!   driver's at `build_bar_per_s`, in pulses (`step_ms`: open, then held)
//!   once a wheel has been under control: the stepped rebuild of the Bosch
//!   cycle, which keeps the pressure near the lock point for longer.
//!
//! With ESC or traction control braking a wheel on its own (no pedal) the
//! return pump and the switching valves build the pressure, at
//! `pump_bar_per_s`.
//!
//! Pressures are carried as a share of the axle's line pressure at full
//! pedal ([`crate::BrakeParams::line_pressure`]), which is what the brake
//! torque scales with, so the unit needs the hardware form of `[brakes]`.
//!
//! # ABS: the control cycle
//!
//! Per wheel, after the Bosch Automotive Handbook's description of the
//! cycle on a high-friction surface (a threshold `-a` on the wheel's
//! circumferential deceleration and `lambda1` on its slip):
//!
//! ```text
//!   follow (driver's pressure) --wheel decel past -a--> hold
//!   follow, hold or build --slip past lambda1--> dump
//!   hold --decel gone--> build
//!   dump --decel back under -a--> recover (hold while the wheel spins up)
//!   recover --slip back under lambda1--> stepped build
//!   stepped build --decel past -a--> hold
//!   stepped build --pressure back at the driver's--> follow
//! ```
//!
//! Two departures from the handbook's cycle, both measured on the Golf:
//!
//! - Only the slip dumps: a deceleration past `-a` alone holds. As the
//!   pressure steps up the tire's force builds over its relaxation length,
//!   and until it has the wheel decelerates at several g; dumping on that
//!   (as the handbook's cycle does after its first) dumped every step.
//! - The rebuild starts once the wheel is back under `lambda1`, not when
//!   its acceleration has fallen below a `+a`: waiting let the wheel run
//!   up to ~2 % slip each cycle, 1 m longer from 100 km/h.
//!
//! **Yaw moment build-up delay** (`yaw_moment_bar_per_s`, the handbook's
//! GMA): from the first dump on a front wheel in a stop, the front wheel
//! with the higher pressure is held to the other's plus an allowance that
//! grows at that rate. On a split-friction road the low side's wheel is
//! dumped first and deepest, so the yaw moment of the unequal braking
//! builds slowly enough for a driver to steer against it; on an even road
//! the two fronts cycle together and it hardly bites.
//!
//! The slip is against a reference speed the unit builds from the wheel
//! speeds (no ground-speed sensor): the fastest wheel, moving no faster
//! than the ESC sensor cluster's longitudinal accelerometer reads plus
//! [`REFERENCE_MARGIN_G`], not rising at all while the brakes are on (a
//! wheel spinning up past the car as it recovers, or ringing through the
//! driveline, would lift it), and never falling faster than
//! `reference_decel_g`. A wheel slips when it is `slip_threshold` of the
//! reference plus `slip_speed` slower: at walking pace a slip ratio means
//! little, and the wheels' speeds ring through the driveline. The
//! wheel speeds are each wheel's spin times its tire's rolling radius at
//! the static load (the sensors' calibration). The rear wheels are controlled together
//! on the lower of the two ("select low"), which keeps the rear stable on a
//! split-friction road. Below `min_speed_kmh` the ABS lets the wheels lock
//! (the stop's last metres). The wheel-speed signals pass a first-order
//! filter ([`SENSOR_FILTER`]) first.
//!
//! # Traction control (`[traction_control]`)
//!
//! The driven wheels' slip against the undriven ones' speed (an all-wheel
//! drive car: the slowest wheel), with `slip_speed` added at walking pace
//! where a slip ratio means little. Past `target_slip` the engine's torque
//! is cut (`cut_gain`, ignition retard and the throttle: what the engine
//! may give is capped), and it comes back at `recover_per_s` below it;
//! the cap reaches the engine through `response_ms`. Below [`STALL_GUARD`]
//! times the idle speed the engine has all it asks for. With `brake_gain` a
//! driven wheel spinning faster than the other on its axle is braked by
//! the pump (the "electronic differential lock") below `brake_max_kmh`.
//!
//! # Stability control (`[stability_control]`)
//!
//! A linear bicycle model gives the yaw rate the driver asks for,
//!
//! ```text
//!   r_ref = v delta / (L + K v^2),   |r_ref| <= a_max / v
//! ```
//!
//! with `delta` the steering wheel over the ratio, `K` the car's
//! understeer gradient and `a_max` its grip (`max_lateral_g`), lagged by
//! `reference_lag_ms` (the car's own yaw response). Past a
//! deadband, more yaw than that (oversteer) brakes the outside front
//! wheel, less (understeer) the inside rear, each in proportion to the
//! error and through the pump. With the driver braking, oversteer also
//! takes pressure off the inside wheels (the ones on the side the car is
//! turning to), down to the outside ones' less the same share: on a
//! split-friction stop that is what holds the car straight.
//!
//! **Every number in the tables is an estimate** ([est] in the car files):
//! no maker publishes its thresholds. They are set so the wheels cycle at
//! the 4-10 Hz the handbook gives for ABS on a dry road.

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use crate::car::{FL, FR, RL, RR};
use crate::GRAVITY;
use serde::Deserialize;
use std::fmt;

/// How much faster than the accelerometer reads the reference speed may
/// fall [g] [est]: the sensor's error and the slope it cannot tell from
/// braking.
pub const REFERENCE_MARGIN_G: f64 = 0.1;

/// Time constant of the filter on each wheel-speed signal [s] [est]: the
/// ECU's input filtering, which keeps a tire's carcass ringing against its
/// rim (strongest at walking pace) out of the reference and the slip.
pub const SENSOR_FILTER: f64 = 0.015;

/// Traction control lets the engine have all it asks for below this share
/// of its idle speed [-] [est]: the engine's controller does not cut
/// torque the engine needs to keep running.
pub const STALL_GUARD: f64 = 1.5;

/// `[brakes.abs]`: the hydraulic unit and the ABS controller.
#[derive(Debug, Clone, Copy, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AbsParams {
    /// The control unit's loop: how often it samples the wheel speeds and
    /// switches the valves [ms].
    pub cycle_ms: f64,
    /// `-a`: the wheel's circumferential deceleration that closes its
    /// inlet [g].
    pub decel_threshold_g: f64,
    /// `lambda1`: the slip past which the pressure is dumped [-], and what
    /// is added to it as a speed [m/s].
    pub slip_threshold: f64,
    pub slip_speed: f64,
    /// Pressure fall with the outlet open [bar/s].
    pub dump_bar_per_s: f64,
    /// Pressure rise with the inlet open, from the master cylinder
    /// [bar/s].
    pub build_bar_per_s: f64,
    /// The stepped rebuild: inlet open, then held [ms].
    pub step_ms: [f64; 2],
    /// The return pump building pressure with no pedal (ESC, traction
    /// control) [bar/s].
    pub pump_bar_per_s: f64,
    /// Below this the ABS lets the wheels lock [km/h].
    pub min_speed_kmh: f64,
    /// The reference speed falls no faster than this [g].
    pub reference_decel_g: f64,
    /// Yaw moment build-up delay: how fast the high-friction front wheel's
    /// pressure may rise past the low one's on a split-friction road
    /// [bar/s]; absent: no delay.
    #[serde(default)]
    pub yaw_moment_bar_per_s: Option<f64>,
}

/// `[traction_control]`
#[derive(Debug, Clone, Copy, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct TractionParams {
    /// The control unit's loop [ms].
    pub cycle_ms: f64,
    /// Driven-wheel slip it holds [-].
    pub target_slip: f64,
    /// Added to the slip allowed, over the speed: at walking pace a wheel
    /// may turn this much faster than the car [m/s].
    pub slip_speed: f64,
    /// Torque cut per second per unit of slip over the target [1/s].
    pub cut_gain: f64,
    /// Torque given back per second under the target [1/s].
    pub recover_per_s: f64,
    /// The cut's share at once, per unit of slip over the target (the
    /// ignition retard's quick part) [-].
    pub retard_gain: f64,
    /// The least share of the engine's torque it leaves [-].
    pub min_torque: f64,
    /// How fast the engine follows the cap [ms].
    pub response_ms: f64,
    /// Brake on a driven wheel spinning faster than the other on its axle:
    /// pressure share per m/s of the difference past `brake_slip_speed`
    /// [1/(m/s)]; 0 or absent: none.
    #[serde(default)]
    pub brake_gain: f64,
    #[serde(default)]
    pub brake_slip_speed: f64,
    /// The brake intervention works below this [km/h].
    #[serde(default)]
    pub brake_max_kmh: f64,
}

/// `[stability_control]`
#[derive(Debug, Clone, Copy, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct StabilityParams {
    /// The control unit's loop [ms].
    pub cycle_ms: f64,
    /// The reference model's understeer gradient [deg/g].
    pub understeer_deg_per_g: f64,
    /// The reference yaw rate is held to this lateral acceleration [g].
    pub max_lateral_g: f64,
    /// The reference follows the steering through a first-order lag of
    /// this time constant [ms]: the car's own yaw response, so a car
    /// turning in as fast as it can is not taken for one that understeers.
    #[serde(default)]
    pub reference_lag_ms: f64,
    /// Yaw-rate error it lets go [deg/s].
    pub deadband_deg_s: f64,
    /// Pressure share per deg/s of error past the deadband: too much yaw
    /// (the outside front braked) and too little (the inside rear)
    /// [1/(deg/s)].
    pub oversteer_gain: f64,
    pub understeer_gain: f64,
    /// The most pressure share one intervention asks for [-].
    pub max_share: f64,
    /// It works above this [km/h].
    pub min_speed_kmh: f64,
}

impl AbsParams {
    pub fn validate(&self) -> Result<(), String> {
        let checks = [
            (self.cycle_ms > 0.0 && self.cycle_ms <= 100.0, "cycle_ms must be in (0, 100]"),
            (self.decel_threshold_g > 0.0, "decel_threshold_g must be > 0"),
            (self.slip_threshold > 0.0 && self.slip_threshold < 1.0, "slip_threshold must be in (0, 1)"),
            (self.slip_speed >= 0.0, "slip_speed must be >= 0"),
            (self.dump_bar_per_s > 0.0, "dump_bar_per_s must be > 0"),
            (self.build_bar_per_s > 0.0, "build_bar_per_s must be > 0"),
            (self.step_ms[0] > 0.0 && self.step_ms[1] >= 0.0, "step_ms must be [open > 0, held >= 0]"),
            (self.pump_bar_per_s > 0.0, "pump_bar_per_s must be > 0"),
            (self.min_speed_kmh >= 0.0, "min_speed_kmh must be >= 0"),
            (self.reference_decel_g > 0.0, "reference_decel_g must be > 0"),
            (self.yaw_moment_bar_per_s.is_none_or(|r| r > 0.0), "yaw_moment_bar_per_s must be > 0"),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err(format!("brakes.abs.{msg}")),
            None => Ok(()),
        }
    }
}

impl TractionParams {
    pub fn validate(&self) -> Result<(), String> {
        let checks = [
            (self.cycle_ms > 0.0 && self.cycle_ms <= 100.0, "cycle_ms must be in (0, 100]"),
            (self.target_slip > 0.0 && self.target_slip < 1.0, "target_slip must be in (0, 1)"),
            (self.slip_speed >= 0.0, "slip_speed must be >= 0"),
            (self.cut_gain >= 0.0 && self.recover_per_s > 0.0 && self.retard_gain >= 0.0, "cut_gain and retard_gain must be >= 0, recover_per_s > 0"),
            ((0.0..1.0).contains(&self.min_torque), "min_torque must be in [0, 1)"),
            (self.response_ms >= 0.0, "response_ms must be >= 0"),
            (self.brake_gain >= 0.0 && self.brake_slip_speed >= 0.0 && self.brake_max_kmh >= 0.0, "brake_gain, brake_slip_speed and brake_max_kmh must be >= 0"),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err(format!("traction_control.{msg}")),
            None => Ok(()),
        }
    }
}

impl StabilityParams {
    pub fn validate(&self) -> Result<(), String> {
        let checks = [
            (self.cycle_ms > 0.0 && self.cycle_ms <= 100.0, "cycle_ms must be in (0, 100]"),
            (self.understeer_deg_per_g >= 0.0, "understeer_deg_per_g must be >= 0"),
            (self.max_lateral_g > 0.0, "max_lateral_g must be > 0"),
            (self.reference_lag_ms >= 0.0, "reference_lag_ms must be >= 0"),
            (self.deadband_deg_s >= 0.0, "deadband_deg_s must be >= 0"),
            (self.oversteer_gain >= 0.0 && self.understeer_gain >= 0.0, "oversteer_gain and understeer_gain must be >= 0"),
            ((0.0..=1.0).contains(&self.max_share), "max_share must be in [0, 1]"),
            (self.min_speed_kmh >= 0.0, "min_speed_kmh must be >= 0"),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err(format!("stability_control.{msg}")),
            None => Ok(()),
        }
    }
}

/// Which aids the driver has switched on (all, by default). An aid the
/// car file does not have stays off whatever this says.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct DriverAids {
    pub abs: bool,
    pub tc: bool,
    pub esc: bool,
}

impl Default for DriverAids {
    fn default() -> Self {
        Self { abs: true, tc: true, esc: true }
    }
}

impl DriverAids {
    pub const OFF: Self = Self { abs: false, tc: false, esc: false };
}

/// The aids over a step, for the HUD, telemetry and the tests.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AidsOutput {
    /// Each wheel's pressure as a share of its axle's full-pedal line
    /// pressure [-] [FL, FR, RL, RR]; the driver's without the unit.
    pub pressure: [f64; 4],
    /// Each wheel's ABS is modulating (holding, dumping or rebuilding).
    pub abs: [bool; 4],
    /// The cap traction control puts on the engine's torque, as it
    /// reaches the engine [-] (1: none).
    pub torque_cap: f64,
    /// Traction control is cutting the torque or braking a wheel.
    pub tc_active: bool,
    /// ESC is braking a wheel.
    pub esc_active: bool,
    /// The yaw rate ESC's reference model asks for [rad/s] (0 without ESC).
    pub yaw_reference: f64,
    /// The reference speed the unit has built from the wheel speeds [m/s].
    pub reference_speed: f64,
}

impl AidsOutput {
    /// Any wheel under ABS control.
    pub fn abs_active(&self) -> bool {
        self.abs.iter().any(|&a| a)
    }
}

/// What the aids' controller reads as the step begins.
#[derive(Debug, Clone, Copy)]
pub struct AidsInput {
    /// Each wheel's speed from its sensor: spin times its rolling radius
    /// [m/s].
    pub wheel_speed: [f64; 4],
    /// The pressure share the driver's pedal gives each axle [front, rear]
    /// (after the master cylinder and any vapour).
    pub pedal: [f64; 2],
    /// The driven wheels.
    pub driven: [bool; 4],
    /// Road-wheel steer the driver asks for (the steering wheel through
    /// the rack's gear, [`crate::params::SteeringParams::road_wheel`],
    /// held at the lock) [rad], positive left.
    pub steer: f64,
    /// Yaw rate from the sensor [rad/s].
    pub yaw_rate: f64,
    /// Longitudinal acceleration from the sensor (specific force, + ahead)
    /// [m/s^2].
    pub accel_x: f64,
    /// The engine's speed and its idle [rpm].
    pub engine_rpm: f64,
    pub idle_rpm: f64,
    /// The axles' line pressure at full pedal [Pa] [front, rear].
    pub line_pressure: [f64; 2],
    pub wheelbase: f64,
}

/// One wheel's ABS phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Phase {
    /// Inlet open: the driver's pressure (and the pump's).
    #[default]
    Follow,
    /// Inlet closed after the wheel decelerated past `-a`.
    Hold,
    /// Outlet open.
    Dump,
    /// Held while the wheel spins up again.
    Recover,
    /// The stepped rebuild towards the driver's pressure.
    Build,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct WheelChannel {
    phase: Phase,
    /// The wheel's pressure (share of full pedal).
    pressure: f64,
    /// The pump's pressure for ESC or traction control.
    active: f64,
    /// The wheel's speed at the last sample [m/s] (None before the first),
    /// its acceleration over the sample [m/s^2] and its slip [-].
    speed: Option<f64>,
    accel: f64,
    /// How much slower than the reference speed it turns [m/s], and that
    /// speed [m/s].
    slip: f64,
    reference: f64,
    /// Time into the stepped rebuild [s].
    pulse: f64,
    /// Under ABS control since the pedal went down.
    controlled: bool,
}

impl Default for WheelChannel {
    fn default() -> Self {
        Self { phase: Phase::Follow, pressure: 0.0, active: 0.0, speed: None, accel: 0.0, slip: 0.0, reference: 0.0, pulse: 0.0, controlled: false }
    }
}

/// The aids' tables a car file has (`[brakes.abs]`, `[traction_control]`,
/// `[stability_control]`): read-only, on the car's model (APE-399). The
/// state they step is an [`AidsState`] the car keeps.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AidsParams {
    abs: Option<AbsParams>,
    tc: Option<TractionParams>,
    esc: Option<StabilityParams>,
}

/// The aids' state: the control unit and the hydraulic unit, and the
/// driver's switches. Plain `Copy` data; its tables are [`AidsParams`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AidsState {
    /// Which aids the driver has switched on: a setting the driver may
    /// change at any time, so state, not a table.
    on: DriverAids,
    channels: [WheelChannel; 4],
    /// Time since each controller's last sample [s]: ABS, TC, ESC.
    clock: [f64; 3],
    /// The reference speed [m/s]; None before the first step.
    reference: Option<f64>,
    /// Each wheel's speed signal after the unit's filter [m/s]; None
    /// before the first step.
    filtered: Option<[f64; 4]>,
    /// What traction control and ESC ask the pump for, per wheel.
    tc_request: [f64; 4],
    esc_request: [f64; 4],
    /// Traction control: the torque cap's slow part (throttle, through
    /// the engine's lag), as commanded and as the engine has it, and its
    /// quick part (ignition retard).
    cap: f64,
    engine_cap: f64,
    retard: f64,
    tc_cutting: bool,
    yaw_reference: f64,
    /// ESC's cap on each wheel's pressure while the driver brakes, as a
    /// share of the opposite wheel's [-] (1: none).
    esc_relief: [f64; 4],
    /// The yaw moment build-up delay's allowance over the low front wheel
    /// [share of full pedal].
    split_allowance: f64,
}

impl Default for AidsState {
    /// At rest, every aid switched on.
    fn default() -> Self {
        Self {
            on: DriverAids::default(),
            channels: [WheelChannel::default(); 4],
            clock: [f64::INFINITY; 3],
            reference: None,
            filtered: None,
            tc_request: [0.0; 4],
            esc_request: [0.0; 4],
            cap: 1.0,
            engine_cap: 1.0,
            retard: 0.0,
            tc_cutting: false,
            yaw_reference: 0.0,
            esc_relief: [1.0; 4],
            split_allowance: 0.0,
        }
    }
}

impl AidsState {
    /// Switch aids on or off (the driver's buttons).
    pub fn set_on(&mut self, on: DriverAids) {
        self.on = on;
    }

    pub fn on(&self) -> DriverAids {
        self.on
    }

    /// Back to rest (a car placed on the grid), the switches kept.
    pub fn reset(&mut self) {
        *self = Self { on: self.on, ..Self::default() };
    }

    /// As `{:?}` printed the aids when they owned their tables (before
    /// APE-399): what `Car::state_digest` hashes, so a replay recorded
    /// then still checks.
    pub(crate) fn legacy_debug<'a>(&'a self, params: &'a AidsParams) -> impl fmt::Debug + 'a {
        #[derive(Debug)]
        #[allow(dead_code)] // read by Debug alone
        struct Aids<'a> {
            abs: &'a Option<AbsParams>,
            tc: &'a Option<TractionParams>,
            esc: &'a Option<StabilityParams>,
            on: DriverAids,
            channels: &'a [WheelChannel; 4],
            clock: [f64; 3],
            reference: Option<f64>,
            filtered: Option<[f64; 4]>,
            tc_request: [f64; 4],
            esc_request: [f64; 4],
            cap: f64,
            engine_cap: f64,
            retard: f64,
            tc_cutting: bool,
            yaw_reference: f64,
            esc_relief: [f64; 4],
            split_allowance: f64,
        }
        Aids {
            abs: &params.abs,
            tc: &params.tc,
            esc: &params.esc,
            on: self.on,
            channels: &self.channels,
            clock: self.clock,
            reference: self.reference,
            filtered: self.filtered,
            tc_request: self.tc_request,
            esc_request: self.esc_request,
            cap: self.cap,
            engine_cap: self.engine_cap,
            retard: self.retard,
            tc_cutting: self.tc_cutting,
            yaw_reference: self.yaw_reference,
            esc_relief: self.esc_relief,
            split_allowance: self.split_allowance,
        }
    }
}

impl AidsParams {
    /// The aids a car file has; None with none of the tables.
    pub fn new(abs: Option<AbsParams>, tc: Option<TractionParams>, esc: Option<StabilityParams>) -> Option<Self> {
        (abs.is_some() || tc.is_some() || esc.is_some()).then_some(Self { abs, tc, esc })
    }

    /// Which aids the car has.
    pub fn fitted(&self) -> DriverAids {
        DriverAids { abs: self.abs.is_some(), tc: self.tc.is_some(), esc: self.esc.is_some() }
    }

    /// Advance the control unit and the hydraulic unit by `dt` on what the
    /// sensors read as the step begins: each wheel's pressure share (the
    /// driver's, modulated, or the pump's), the throttle that reaches the
    /// engine, and what the aids did. The tables are read, `state` is
    /// written.
    pub fn step(&self, state: &mut AidsState, input: &AidsInput, throttle: f64, dt: f64) -> ([f64; 4], f64, AidsOutput) {
        let abs = self.abs.filter(|_| state.on.abs);
        let tc = self.tc.filter(|_| state.on.tc);
        let esc = self.esc.filter(|_| state.on.esc);
        // The reference speed: the fastest wheel, moving no faster than
        // the accelerometer says the car does (with a margin either way),
        // and falling no faster than the unit allows.
        // The sensor signals through the unit's filter.
        let a = dt / (SENSOR_FILTER + dt);
        let speeds = match state.filtered {
            None => input.wheel_speed,
            Some(f) => std::array::from_fn(|i| f[i] + a * (input.wheel_speed[i] - f[i])),
        };
        state.filtered = Some(speeds);
        let fastest = speeds.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let margin = REFERENCE_MARGIN_G * GRAVITY;
        let fall = ((-input.accel_x).max(0.0) + margin).min(abs.map_or(1.5, |a| a.reference_decel_g) * GRAVITY) * dt;
        let braking = input.pedal.iter().any(|&p| p > 0.0) || state.channels.iter().any(|c| c.active > 0.0);
        let rise = if braking { 0.0 } else { (input.accel_x + margin).max(0.0) * dt };
        let v_ref = match state.reference {
            None => fastest,
            Some(r) => fastest.clamp(r - fall, r + rise),
        };
        state.reference = Some(v_ref);

        // Traction control: the engine's cap and the brake on a spinning
        // wheel.
        match tc {
            Some(t) => {
                state.clock[1] += dt;
                if state.clock[1] >= t.cycle_ms * 1e-3 {
                    let period = state.clock[1].min(t.cycle_ms * 1e-3).max(dt);
                    state.clock[1] = 0.0;
                    state.traction(&t, input, period);
                }
                let tau = t.response_ms * 1e-3;
                state.engine_cap += (state.cap - state.engine_cap) * if tau > 0.0 { dt / (tau + dt) } else { 1.0 };
            }
            None => {
                (state.cap, state.engine_cap, state.retard, state.tc_cutting) = (1.0, 1.0, 0.0, false);
                state.tc_request = [0.0; 4];
            }
        }
        // ESC: a single wheel braked to the reference yaw rate.
        match esc {
            Some(e) => {
                state.clock[2] += dt;
                if state.clock[2] >= e.cycle_ms * 1e-3 {
                    let period = state.clock[2].min(e.cycle_ms * 1e-3).max(dt);
                    state.clock[2] = 0.0;
                    state.stability(&e, input, v_ref, period);
                }
            }
            None => {
                state.esc_request = [0.0; 4];
                state.esc_relief = [1.0; 4];
                state.yaw_reference = 0.0;
            }
        }

        // ABS: sample the wheels, then move each wheel's pressure.
        let mut sampled = false;
        if let Some(a) = abs {
            state.clock[0] += dt;
            if state.clock[0] >= a.cycle_ms * 1e-3 {
                let period = state.clock[0].min(a.cycle_ms * 1e-3).max(dt);
                state.clock[0] = 0.0;
                sampled = true;
                for (i, c) in state.channels.iter_mut().enumerate() {
                    let v = speeds[i];
                    c.accel = c.speed.map_or(0.0, |s| (v - s) / period);
                    c.speed = Some(v);
                    c.reference = v_ref;
                    c.slip = v_ref - v; // [m/s]
                }
            }
        }
        let unit = self.abs; // the hydraulic unit comes with [brakes.abs]
        let mut pressure = [0.0; 4];
        for (i, c) in state.channels.iter_mut().enumerate() {
            let axle = usize::from(i >= RL);
            let pedal = input.pedal[axle];
            let bar = input.line_pressure[axle].max(1e5) * 1e-5; // full pedal [bar]
            // The pump: towards what ESC or traction control asks.
            let request = state.tc_request[i].max(state.esc_request[i]).clamp(0.0, 1.0);
            c.active = match unit {
                Some(u) if request > c.active => (c.active + u.pump_bar_per_s / bar * dt).min(request),
                Some(u) => (c.active - u.dump_bar_per_s / bar * dt).max(request),
                None => 0.0,
            };
            let demand = pedal.max(c.active);
            match abs {
                Some(a) if v_ref * 3.6 >= a.min_speed_kmh && demand > 0.0 => {
                    if sampled {
                        abs_sample(c, &a, demand);
                    }
                    // Through the inlet from the master cylinder, or from
                    // the pump.
                    let build = if pedal >= demand { a.build_bar_per_s } else { a.pump_bar_per_s } / bar * dt;
                    c.pressure = match c.phase {
                        Phase::Follow => demand,
                        Phase::Hold | Phase::Recover => c.pressure,
                        Phase::Dump => (c.pressure - a.dump_bar_per_s / bar * dt).max(0.0),
                        Phase::Build => {
                            let open = c.pulse % ((a.step_ms[0] + a.step_ms[1]) * 1e-3) < a.step_ms[0] * 1e-3;
                            c.pulse += dt;
                            c.pressure + if open { build } else { 0.0 }
                        }
                    }
                    .min(demand);
                    if c.phase == Phase::Build && c.pressure >= demand {
                        c.phase = Phase::Follow;
                    }
                    // The pump never holds more than the wheel has.
                    if c.phase != Phase::Follow {
                        c.active = c.active.min(c.pressure);
                    }
                }
                _ => {
                    c.phase = Phase::Follow;
                    c.controlled = false;
                    c.pressure = demand;
                }
            }
            if demand == 0.0 {
                c.controlled = false;
            }
            pressure[i] = c.pressure;
        }
        // Select low at the rear: under control, both rear wheels have the
        // lower pressure of the two (the pump's own kept).
        if abs.is_some() && (state.channels[RL].phase != Phase::Follow || state.channels[RR].phase != Phase::Follow) {
            let low = pressure[RL].min(pressure[RR]);
            for i in [RL, RR] {
                pressure[i] = low.max(state.channels[i].active.min(pressure[i]));
            }
        }
        // The yaw moment build-up delay: one front under control, the
        // other not.
        match abs.and_then(|a| a.yaw_moment_bar_per_s) {
            Some(rate) if state.channels[FL].controlled || state.channels[FR].controlled => {
                state.split_allowance += rate / (input.line_pressure[0].max(1e5) * 1e-5) * dt;
                let (high, low) = if pressure[FL] > pressure[FR] { (FL, FR) } else { (FR, FL) };
                let cap = pressure[low] + state.split_allowance;
                if pressure[high] > cap {
                    pressure[high] = cap;
                    let c = &mut state.channels[high];
                    c.pressure = c.pressure.min(cap);
                }
            }
            _ => state.split_allowance = 0.0,
        }
        // ESC takes pressure off the inside wheels.
        if esc.is_some() {
            for (i, share) in state.esc_relief.into_iter().enumerate() {
                if share < 1.0 {
                    pressure[i] = pressure[i].min((share * pressure[i ^ 1]).max(state.channels[i].active));
                }
            }
        }

        // The engine's controller never cuts below what keeps it running.
        let cap = match tc {
            Some(_) if input.engine_rpm < STALL_GUARD * input.idle_rpm => 1.0,
            Some(t) => (state.engine_cap - state.retard).max(t.min_torque),
            None => 1.0,
        };
        let out = AidsOutput {
            pressure,
            abs: std::array::from_fn(|i| abs.is_some() && state.channels[i].phase != Phase::Follow),
            torque_cap: cap,
            tc_active: (state.tc_cutting && throttle > cap) || state.tc_request.iter().any(|&q| q > 0.0),
            esc_active: state.esc_request.iter().any(|&q| q > 0.0),
            yaw_reference: state.yaw_reference,
            reference_speed: v_ref,
        };
        (pressure, throttle.min(cap), out)
    }

}

impl AidsState {
    fn traction(&mut self, t: &TractionParams, input: &AidsInput, period: f64) {
        let s = &input.wheel_speed;
        // The car's speed: the undriven wheels' mean (all-wheel drive: the
        // slowest wheel).
        let (sum, n) = (0..4).filter(|&i| !input.driven[i]).fold((0.0, 0.0), |(a, n), i| (a + s[i], n + 1.0));
        let v = if n > 0.0 { sum / n } else { s.iter().copied().fold(f64::INFINITY, f64::min) }.max(0.0);
        let fastest = (0..4).filter(|&i| input.driven[i]).map(|i| s[i]).fold(f64::NEG_INFINITY, f64::max);
        // Slip past the target (plus the walking-pace allowance), as a
        // share of the speed (at least 2 m/s).
        let over = (fastest - v * (1.0 + t.target_slip) - t.slip_speed) / v.max(2.0);
        self.cap = if over > 0.0 { (self.cap - t.cut_gain * over * period).max(t.min_torque) } else { (self.cap + t.recover_per_s * period).min(1.0) };
        self.retard = (t.retard_gain * over).clamp(0.0, 1.0);
        self.tc_cutting = over > 0.0 || self.cap < 1.0;
        // A driven wheel spinning faster than its partner: braked.
        self.tc_request = [0.0; 4];
        if t.brake_gain > 0.0 && v * 3.6 < t.brake_max_kmh {
            for (l, r) in [(FL, FR), (RL, RR)] {
                if input.driven[l] && input.driven[r] {
                    for (me, other) in [(l, r), (r, l)] {
                        let excess = s[me] - s[other] - t.brake_slip_speed;
                        self.tc_request[me] = (t.brake_gain * excess).clamp(0.0, 1.0);
                    }
                }
            }
        }
    }

    fn stability(&mut self, e: &StabilityParams, input: &AidsInput, v: f64, period: f64) {
        let k = e.understeer_deg_per_g.to_radians() / GRAVITY;
        let reference = v * input.steer / (input.wheelbase + k * v * v);
        let limit = e.max_lateral_g * GRAVITY / v.max(1.0);
        let tau = e.reference_lag_ms * 1e-3;
        self.yaw_reference += (reference.clamp(-limit, limit) - self.yaw_reference) * period / (tau + period);
        self.esc_request = [0.0; 4];
        self.esc_relief = [1.0; 4];
        if v * 3.6 < e.min_speed_kmh {
            return;
        }
        let (r, r_ref) = (input.yaw_rate, self.yaw_reference);
        let band = e.deadband_deg_s.to_radians();
        // Which way the car turns: as asked, or as it yaws when asked for
        // nearly nothing. Turning left, the outside wheels are the right.
        let left = if r_ref.abs() > band { r_ref > 0.0 } else { r > 0.0 };
        let sign = if left { 1.0 } else { -1.0 };
        let excess = sign * (r - r_ref); // > 0: more yaw than asked (oversteer)
        if excess > band {
            let share = (e.oversteer_gain * (excess - band).to_degrees()).min(e.max_share);
            self.esc_request[if left { FR } else { FL }] = share;
            // With the driver braking, the inside wheels give up pressure.
            if input.pedal.iter().any(|&p| p > 0.0) {
                for i in if left { [FL, RL] } else { [FR, RR] } {
                    self.esc_relief[i] = 1.0 - share;
                }
            }
        } else if -excess > band && r_ref.abs() > band {
            self.esc_request[if left { RL } else { RR }] = (e.understeer_gain * (-excess - band).to_degrees()).min(e.max_share);
        }
    }
}

/// One ABS sample of a wheel: the phase it switches to.
fn abs_sample(c: &mut WheelChannel, a: &AbsParams, demand: f64) {
    let decel = -c.accel > a.decel_threshold_g * GRAVITY;
    let slipping = c.slip > a.slip_threshold * c.reference + a.slip_speed;
    let next = match c.phase {
        Phase::Follow | Phase::Hold | Phase::Build if slipping => Phase::Dump,
        Phase::Follow | Phase::Build if decel => Phase::Hold,
        Phase::Hold if !decel => Phase::Build,
        Phase::Dump if !decel => Phase::Recover,
        Phase::Recover if decel && slipping => Phase::Dump,
        Phase::Recover if !slipping => Phase::Build,
        Phase::Build if c.pressure >= demand => Phase::Follow,
        phase => phase,
    };
    if next == Phase::Dump {
        c.controlled = true;
    }
    if next == Phase::Build && c.phase != Phase::Build {
        c.pulse = 0.0;
    }
    c.phase = next;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::car::{Car, Controls};
    use crate::ground::Ground;
    use crate::params::CarDefinition;
    use apex_core::surface::SurfaceProperties;
    use std::path::Path;

    /// The Golf GTI's tables (APE-264; the car went in 425ecff), on the
    /// FF1600: the only car file today, and it has none.
    const TABLES: &str = "
[abs]
cycle_ms = 10.0
decel_threshold_g = 1.6
slip_threshold = 0.10
slip_speed = 0.5
dump_bar_per_s = 1500.0
build_bar_per_s = 1000.0
step_ms = [10.0, 30.0]
pump_bar_per_s = 250.0
min_speed_kmh = 5.0
reference_decel_g = 1.3
yaw_moment_bar_per_s = 60.0

[tc]
cycle_ms = 10.0
target_slip = 0.10
slip_speed = 0.5
cut_gain = 20.0
recover_per_s = 1.0
retard_gain = 3.0
min_torque = 0.1
response_ms = 80.0
brake_gain = 0.3
brake_slip_speed = 1.0
brake_max_kmh = 40.0

[esc]
cycle_ms = 10.0
understeer_deg_per_g = 1.1
max_lateral_g = 0.95
reference_lag_ms = 60.0
deadband_deg_s = 3.0
oversteer_gain = 0.08
understeer_gain = 0.04
max_share = 0.6
min_speed_kmh = 20.0
";

    #[derive(Deserialize)]
    struct Tables {
        abs: AbsParams,
        tc: TractionParams,
        esc: StabilityParams,
    }

    /// The FF1600 with all three aids fitted.
    fn aided() -> CarDefinition {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let mut def = CarDefinition::load(&data, "cars/ff1600_placeholder.toml").expect("car data");
        let t: Tables = toml::from_str(TABLES).expect("the tables");
        def.params.brakes.abs = Some(t.abs);
        def.params.traction_control = Some(t.tc);
        def.params.stability_control = Some(t.esc);
        def.params.validate().expect("the FF1600 takes the aids");
        def
    }

    /// The car with `on` switched on, driven through a stop at full pedal
    /// from 90 km/h, a launch at full throttle on a slippery road, and a weave at speed; how
    /// many steps each aid acted in [ABS, TC, ESC].
    fn drive(on: DriverAids) -> (Car, [u32; 3]) {
        let mut car = Car::new(crate::car::tests::as_digested(aided()));
        car.set_aids(on);
        let mut acted = [0; 3];
        let mut count = |out: &AidsOutput| {
            acted[0] += u32::from(out.abs_active());
            acted[1] += u32::from(out.tc_active);
            acted[2] += u32::from(out.esc_active);
        };
        car.set_speed(25.0);
        for _ in 0..2500 {
            count(&car.step(&Controls { brake: 1.0, steering_wheel_angle: 0.05, ..Default::default() }, 1e-3).aids);
        }
        // The launch on a slippery road, so the rears spin.
        let road = |grip| Ground::Plane { grade: 0.0, properties: SurfaceProperties { grip, rolling_resistance: 0.0 } };
        car.set_surface(road(0.3));
        for _ in 0..3000 {
            count(&car.step(&Controls { throttle: 1.0, ..Default::default() }, 1e-3).aids);
        }
        car.set_surface(road(1.0));
        car.set_speed(30.0);
        for k in 0..2000 {
            let t = k as f64 * 1e-3;
            count(&car.step(&Controls { steering_wheel_angle: 1.2 * (std::f64::consts::TAU * 0.7 * t).sin(), throttle: 0.4, ..Default::default() }, 1e-3).aids);
        }
        (car, acted)
    }

    /// The aids' state hashes as it did before their tables moved to the
    /// car's model (APE-399): a replay of a car with aids still checks.
    /// The values were taken at 5a6f40f, before the move.
    #[test]
    fn aided_state_digest_is_unchanged() {
        assert_eq!(Car::new(crate::car::tests::as_digested(aided())).state_digest(), 0x455f_698b_1281_91de, "new");
        let (mut car, acted) = drive(DriverAids::default());
        assert_eq!(acted, [2100, 2570, 1940], "steps each aid acted in");
        assert_eq!(car.state_digest(), 0x0a23_ca9f_7009_b4a9, "driven");
        let (partly, _) = drive(DriverAids { tc: false, ..DriverAids::default() });
        assert_eq!(partly.state_digest(), 0x6259_2111_5596_8358, "traction control off");
        car.place(3.0, -2.0, 0.4);
        assert_eq!(car.state_digest(), 0xe366_b497_47e6_943d, "placed");
    }

    /// The aids' state is part of the car's: two runs agree to the bit, a
    /// switch changes the digest, and placing the car resets the
    /// controllers (the driver's switches kept): at rest nothing acts and
    /// the reference speed starts from the wheels.
    #[test]
    fn aids_are_state_and_reset_when_placed() {
        let run = |on: DriverAids| {
            let mut car = Car::new(aided());
            car.set_aids(on);
            car.set_speed(25.0);
            for _ in 0..1500 {
                car.step(&Controls { brake: 1.0, steering_wheel_angle: 0.3, ..Default::default() }, 1e-3);
            }
            car
        };
        let (a, b) = (run(DriverAids::default()), run(DriverAids::default()));
        assert_eq!(a.state_digest(), b.state_digest());
        let off = run(DriverAids { esc: false, ..DriverAids::default() });
        assert_ne!(a.state_digest(), off.state_digest());
        let switches = DriverAids { tc: false, ..DriverAids::default() };
        let mut placed = run(switches);
        placed.place(0.0, 0.0, 0.0);
        assert_eq!(placed.aids(), Some((DriverAids::default(), switches)));
        let out = placed.step(&Controls::default(), 1e-3).aids;
        assert!(out.reference_speed.abs() < 1e-3 && out.pressure == [0.0; 4] && !out.abs_active() && !out.esc_active && out.torque_cap == 1.0, "{out:?}");
    }

    /// Switched off, the car steps as one without the aids: the driver's
    /// pressure at every wheel, nothing acting, and a full stop locks the
    /// fronts.
    #[test]
    fn aids_switched_off_leave_the_driver_alone() {
        let mut car = Car::new(aided());
        car.set_aids(DriverAids::OFF);
        car.set_speed(25.0);
        let mut locked = false;
        for _ in 0..800 {
            let out = car.step(&Controls { brake: 1.0, throttle: 0.0, ..Default::default() }, 1e-3);
            assert_eq!(out.aids.pressure[0], 1.0);
            assert!(!out.aids.abs_active() && !out.aids.esc_active && !out.aids.tc_active);
            locked |= out.corners[0].wheel.slip_ratio < -0.9;
        }
        assert!(locked, "full pedal locks the fronts without ABS");
    }
}
