#![deny(clippy::disallowed_types)]

use crate::car::{FL, FR, RL, RR};
use crate::GRAVITY;
use serde::Deserialize;
use std::fmt;

pub const REFERENCE_MARGIN_G: f64 = 0.1;

pub const SENSOR_FILTER: f64 = 0.015;

pub const STALL_GUARD: f64 = 1.5;

#[derive(Debug, Clone, Copy, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AbsParams {
    pub cycle_ms: f64,
    pub decel_threshold_g: f64,
    pub slip_threshold: f64,
    pub slip_speed: f64,
    pub dump_bar_per_s: f64,
    pub build_bar_per_s: f64,
    pub step_ms: [f64; 2],
    pub pump_bar_per_s: f64,
    pub min_speed_kmh: f64,
    pub reference_decel_g: f64,
    #[serde(default)]
    pub yaw_moment_bar_per_s: Option<f64>,
}

#[derive(Debug, Clone, Copy, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct TractionParams {
    pub cycle_ms: f64,
    pub target_slip: f64,
    pub slip_speed: f64,
    pub cut_gain: f64,
    pub recover_per_s: f64,
    pub retard_gain: f64,
    pub min_torque: f64,
    pub response_ms: f64,
    #[serde(default)]
    pub brake_gain: f64,
    #[serde(default)]
    pub brake_slip_speed: f64,
    #[serde(default)]
    pub brake_max_kmh: f64,
}

#[derive(Debug, Clone, Copy, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct StabilityParams {
    pub cycle_ms: f64,
    pub understeer_deg_per_g: f64,
    pub max_lateral_g: f64,
    #[serde(default)]
    pub reference_lag_ms: f64,
    pub deadband_deg_s: f64,
    pub oversteer_gain: f64,
    pub understeer_gain: f64,
    pub max_share: f64,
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

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AidsOutput {
    pub pressure: [f64; 4],
    pub abs: [bool; 4],
    pub torque_cap: f64,
    pub tc_active: bool,
    pub esc_active: bool,
    pub yaw_reference: f64,
    pub reference_speed: f64,
}

impl AidsOutput {
    pub fn abs_active(&self) -> bool {
        self.abs.iter().any(|&a| a)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct AidsInput {
    pub wheel_speed: [f64; 4],
    pub pedal: [f64; 2],
    pub driven: [bool; 4],
    pub steer: f64,
    pub yaw_rate: f64,
    pub accel_x: f64,
    pub engine_rpm: f64,
    pub idle_rpm: f64,
    pub line_pressure: [f64; 2],
    pub wheelbase: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Phase {
    #[default]
    Follow,
    Hold,
    Dump,
    Recover,
    Build,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct WheelChannel {
    phase: Phase,
    pressure: f64,
    active: f64,
    speed: Option<f64>,
    accel: f64,
    slip: f64,
    reference: f64,
    pulse: f64,
    controlled: bool,
}

impl Default for WheelChannel {
    fn default() -> Self {
        Self { phase: Phase::Follow, pressure: 0.0, active: 0.0, speed: None, accel: 0.0, slip: 0.0, reference: 0.0, pulse: 0.0, controlled: false }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AidsParams {
    abs: Option<AbsParams>,
    tc: Option<TractionParams>,
    esc: Option<StabilityParams>,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AidsState {
    on: DriverAids,
    channels: [WheelChannel; 4],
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

impl Default for AidsState {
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
    pub fn set_on(&mut self, on: DriverAids) {
        self.on = on;
    }

    pub fn on(&self) -> DriverAids {
        self.on
    }

    pub fn reset(&mut self) {
        *self = Self { on: self.on, ..Self::default() };
    }

    pub(crate) fn legacy_debug<'a>(&'a self, params: &'a AidsParams) -> impl fmt::Debug + 'a {
        #[derive(Debug)]
        #[allow(dead_code)]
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
    pub fn new(abs: Option<AbsParams>, tc: Option<TractionParams>, esc: Option<StabilityParams>) -> Option<Self> {
        (abs.is_some() || tc.is_some() || esc.is_some()).then_some(Self { abs, tc, esc })
    }

    pub fn fitted(&self) -> DriverAids {
        DriverAids { abs: self.abs.is_some(), tc: self.tc.is_some(), esc: self.esc.is_some() }
    }

    pub fn step(&self, state: &mut AidsState, input: &AidsInput, throttle: f64, dt: f64) -> ([f64; 4], f64, AidsOutput) {
        let abs = self.abs.filter(|_| state.on.abs);
        let tc = self.tc.filter(|_| state.on.tc);
        let esc = self.esc.filter(|_| state.on.esc);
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
                    c.slip = v_ref - v;
                }
            }
        }
        let unit = self.abs;
        let mut pressure = [0.0; 4];
        for (i, c) in state.channels.iter_mut().enumerate() {
            let axle = usize::from(i >= RL);
            let pedal = input.pedal[axle];
            let bar = input.line_pressure[axle].max(1e5) * 1e-5;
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
        if abs.is_some() && (state.channels[RL].phase != Phase::Follow || state.channels[RR].phase != Phase::Follow) {
            let low = pressure[RL].min(pressure[RR]);
            for i in [RL, RR] {
                pressure[i] = low.max(state.channels[i].active.min(pressure[i]));
            }
        }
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
        if esc.is_some() {
            for (i, share) in state.esc_relief.into_iter().enumerate() {
                if share < 1.0 {
                    pressure[i] = pressure[i].min((share * pressure[i ^ 1]).max(state.channels[i].active));
                }
            }
        }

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
        let (sum, n) = (0..4).filter(|&i| !input.driven[i]).fold((0.0, 0.0), |(a, n), i| (a + s[i], n + 1.0));
        let v = if n > 0.0 { sum / n } else { s.iter().copied().fold(f64::INFINITY, f64::min) }.max(0.0);
        let fastest = (0..4).filter(|&i| input.driven[i]).map(|i| s[i]).fold(f64::NEG_INFINITY, f64::max);
        let over = (fastest - v * (1.0 + t.target_slip) - t.slip_speed) / v.max(2.0);
        self.cap = if over > 0.0 { (self.cap - t.cut_gain * over * period).max(t.min_torque) } else { (self.cap + t.recover_per_s * period).min(1.0) };
        self.retard = (t.retard_gain * over).clamp(0.0, 1.0);
        self.tc_cutting = over > 0.0 || self.cap < 1.0;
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
        let left = if r_ref.abs() > band { r_ref > 0.0 } else { r > 0.0 };
        let sign = if left { 1.0 } else { -1.0 };
        let excess = sign * (r - r_ref);
        if excess > band {
            let share = (e.oversteer_gain * (excess - band).to_degrees()).min(e.max_share);
            self.esc_request[if left { FR } else { FL }] = share;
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

    #[test]
    #[cfg_attr(not(windows), ignore = "its digest holds the MSVC C library's rounding of sin, exp and powf (APE-487)")]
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
