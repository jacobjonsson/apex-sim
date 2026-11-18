//! Lumped tire temperatures and inflation pressure (Phase 5, first slice).
//!
//! Three thermal nodes per tire:
//!
//! ```text
//!   slip power x share ──> [surface] ──G_sc──> [carcass] ──G_cg──> [gas] ──G_gr──> rim (= air)
//!                            │    │              │    ^
//!              convection(v) │    │ road (Fz)    │    └── rolling loss Crr Fz |v|
//!                            v    v              v convection(v), sidewalls
//!                           air  road           air
//! ```
//!
//! - **surface**: the outer skin of the tread (~0.5 mm), heated by the
//!   friction power of the contact patch (`|Fx Vsx| + |Fy Vsy|`, a share of
//!   it; the rest heats the road), cooled by the air (more with speed), by
//!   the road it touches and into the carcass. It sets the grip.
//! - **carcass**: the rest of the tread and the plies, heated by rolling
//!   hysteresis (the tire's rolling resistance power, growing with speed
//!   and with the horizontal forces: `Structure::hysteresis_load`,
//!   APE-383) and from the surface; slow (minutes).
//! - **gas**: the inflation air at constant volume, so its absolute pressure
//!   follows its temperature (ideal gas): `p = p_set (T_gas / T_set)`.
//!
//! Above `decomposition_temperature_c` the rubber of the surface skin
//! decomposes (APE-369): oils and polymer leave as smoke, and the
//! pyrolysis (endothermic, ~0.4 MJ per kg of rubber lost) and the hot
//! vapour carry the surplus heat away. Its rate grows as an Arrhenius law,
//! doubling every ~10 K, so within a few kelvin of the onset it carries
//! whatever the slip puts in: a stiff one-sided link to that temperature,
//! `decomposition_conductance`, only while the surface is above it. A
//! burnout's spinning tire smokes at about that temperature instead of
//! running away; nothing at racing temperatures reaches it.
//!
//! Each node is advanced by an exact exponential step towards the
//! temperature its neighbours and sources would hold it at (Gauss-Seidel
//! over the three), so the update is stable at any step and agrees between
//! 360 Hz and 1 kHz.
//!
//! Grip: Magic Formula lambda_mu (peak force, not stiffness) as a function
//! of surface temperature, an optimum window that falls off quadratically on
//! either side (`window_grip_loss` at `cold_window` below / `hot_window`
//! above the optimum, never more than `max_grip_loss`), times a small loss
//! for running off the optimum hot pressure.
//!
//! A brush tire with a rubber friction law (`crate::friction`, APE-168)
//! gets its temperature dependence from the law instead: it uses only the
//! pressure factor ([`Thermal::pressure_grip_of`]), and the window stays as
//! the regression target the law is compared with. Its slip heat is the
//! slip power, as the MF's (APE-208): the brush's bristles are elastic, so
//! all the work the slip does on them that they don't store is friction at
//! the road; West & Limebeer (2022) put 0.49 - 0.68 of the slip power into
//! a 0.5 mm surface skin (here `slip_heat_share` x (1 -
//! `slip_heat_to_carcass`) = 0.56). Its road conduction acts on the share of
//! the patch that adheres ([`HeatInput::road_contact`]), their h_tt on the
//! adhering patch.
//!
//! **Every number is an estimate** ([est]): rubber heat capacity and
//! conductivity from handbook values, convection from flat-plate
//! correlations, the window and its losses chosen to be conservative. No
//! thermal measurement of an FF1600 tire (Avon ACB10) is available; the
//! effect on lap time is kept to a few per cent until one is.

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use serde::Deserialize;

/// 0 degC in kelvin.
pub const ZERO_CELSIUS: f64 = 273.15;
/// Standard atmosphere [Pa]: gauge pressure is relative to it.
pub const ATMOSPHERE: f64 = 101_325.0;

/// Thermal and pressure parameters, the optional `[thermal]` section of a
/// tire file. Temperatures in the file are in degC (`_c`), pressures gauge
/// in kPa (`_kpa`); the accessors convert to kelvin and pascal.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Thermal {
    /// Heat capacity of the tread surface layer [J/K].
    pub surface_heat_capacity: f64,
    /// Heat capacity of the carcass (rest of the tread, plies, beads) [J/K].
    pub carcass_heat_capacity: f64,
    /// Heat capacity of the inflation gas at constant volume [J/K].
    pub gas_heat_capacity: f64,
    /// Share of the contact-patch friction power that heats the tire [-];
    /// the rest goes into the road.
    pub slip_heat_share: f64,
    /// Part of the tire's share of slip heat dissipated inside the tread
    /// (hysteresis as the rubber deforms through the patch) rather than at
    /// its surface: it goes to the carcass node [-].
    pub slip_heat_to_carcass: f64,
    /// Conductance surface <-> carcass [W/K].
    pub surface_to_carcass: f64,
    /// Conductance carcass <-> gas (inner liner convection) [W/K].
    pub carcass_to_gas: f64,
    /// Conductance gas <-> rim [W/K]; the rim is taken at air temperature
    /// (no brake heat yet).
    pub gas_to_rim: f64,
    /// Conductance surface <-> road through the contact patch at the
    /// nominal load [W/K]; scales with the square root of load (contact
    /// length) and is zero off the ground.
    pub road_conductance: f64,
    /// Surface convection to the air: `a + b v^0.8` [W/K], v in m/s.
    pub surface_convection: [f64; 2],
    /// Carcass (sidewall) convection to the air: `a + b v^0.8` [W/K].
    pub carcass_convection: [f64; 2],
    /// Surface temperature of peak grip [degC].
    pub optimum_temperature_c: f64,
    /// Below the optimum by this much [K], grip is down `window_grip_loss`.
    pub cold_window: f64,
    /// Above the optimum by this much [K], grip is down `window_grip_loss`.
    pub hot_window: f64,
    /// Grip loss at the window edges [-]; quadratic in between.
    pub window_grip_loss: f64,
    /// Largest grip loss from temperature [-].
    pub max_grip_loss: f64,
    /// Cold inflation pressure, gauge [kPa], set at `set_temperature_c`.
    pub cold_pressure_kpa: f64,
    /// Gas temperature at which `cold_pressure_kpa` was set [degC].
    pub set_temperature_c: f64,
    /// Hot pressure, gauge, at which the tire grips best [kPa].
    pub optimum_pressure_kpa: f64,
    /// Grip loss when the gauge pressure is 20 % off the optimum [-];
    /// quadratic in the relative error.
    pub pressure_grip_loss: f64,
    /// Surface temperature above which the rubber decomposes and its smoke
    /// carries the surplus heat away [degC] (APE-369).
    pub decomposition_temperature_c: f64,
    /// Conductance of that sink above the onset [W/K]: how many watts a
    /// kelvin over it carries off.
    pub decomposition_conductance: f64,
}

impl Default for Thermal {
    /// FF1600 front tire (6.0/21.0-13, ~5.5 kg), all [est]: see the tire
    /// files for the arithmetic.
    fn default() -> Self {
        Self {
            surface_heat_capacity: 260.0,
            carcass_heat_capacity: 7000.0,
            gas_heat_capacity: 40.0,
            slip_heat_share: 0.8,
            slip_heat_to_carcass: 0.3,
            surface_to_carcass: 25.0,
            carcass_to_gas: 8.0,
            gas_to_rim: 3.0,
            road_conductance: 10.0,
            surface_convection: [1.5, 0.8],
            carcass_convection: [1.5, 0.8],
            optimum_temperature_c: 65.0,
            cold_window: 50.0,
            hot_window: 35.0,
            window_grip_loss: 0.05,
            max_grip_loss: 0.08,
            cold_pressure_kpa: 140.0,
            set_temperature_c: 20.0,
            optimum_pressure_kpa: 165.0,
            pressure_grip_loss: 0.02,
            decomposition_temperature_c: 285.0,
            decomposition_conductance: 5000.0,
        }
    }
}

/// Air and road temperature [K].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ambient {
    pub air: f64,
    pub road: f64,
}

impl Ambient {
    pub fn from_celsius(air_c: f64, road_c: f64) -> Self {
        Self { air: air_c + ZERO_CELSIUS, road: road_c + ZERO_CELSIUS }
    }
}

impl Default for Ambient {
    /// 20 degC air, 25 degC road.
    fn default() -> Self {
        Self::from_celsius(20.0, 25.0)
    }
}

/// What heats and cools the tire this step.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HeatInput {
    /// Contact-patch friction power [W] (all of it; `slip_heat_share`
    /// goes into the tire).
    pub slip_power: f64,
    /// Rolling-hysteresis power [W]: rolling resistance x speed, on the
    /// load the hysteresis works on (`Structure::hysteresis_load`).
    pub rolling_power: f64,
    /// Wheel speed over the ground [m/s], for convection.
    pub speed: f64,
    /// Vertical load [N]; zero off the ground.
    pub fz: f64,
    /// Load at which `road_conductance` applies [N].
    pub nominal_load: f64,
    /// Road contact relative to the nominal patch [-], when the force model
    /// knows it (the brush: adhering share of the patch times its length
    /// over the nominal length). `None`: sqrt(fz / nominal_load), the patch
    /// length of a fully adhering patch.
    pub road_contact: Option<f64>,
}

/// Where a step's heat went [W]: what came in (slip heat into the surface
/// and the carcass, rolling hysteresis into the carcass) and what left
/// (to the air from the surface and the carcass, to the road, through the
/// gas to the rim, as smoke). At the step's end temperatures; for logs and
/// heat budgets, not used by the model.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HeatFlows {
    pub slip_to_surface: f64,
    pub slip_to_carcass: f64,
    pub rolling: f64,
    pub surface_to_air: f64,
    pub to_road: f64,
    pub carcass_to_air: f64,
    pub to_rim: f64,
    pub smoke: f64,
}

/// Node temperatures [K].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalState {
    pub surface: f64,
    pub carcass: f64,
    pub gas: f64,
}

impl ThermalState {
    /// Every node at `t` [K].
    pub fn uniform(t: f64) -> Self {
        Self { surface: t, carcass: t, gas: t }
    }
}

/// Exact step of `C dT/dt = P + sum G_j (T_j - T)` with the neighbours held:
/// relaxes towards `(P + sum G_j T_j) / sum G_j` with time constant C / sum G.
fn relax(t: f64, capacity: f64, power: f64, links: &[(f64, f64)], dt: f64) -> f64 {
    let g: f64 = links.iter().map(|l| l.0).sum();
    if g <= 0.0 {
        return t + power * dt / capacity;
    }
    let target = (power + links.iter().map(|(gj, tj)| gj * tj).sum::<f64>()) / g;
    target + (t - target) * (-g * dt / capacity).exp()
}

impl Thermal {
    pub fn optimum_temperature(&self) -> f64 {
        self.optimum_temperature_c + ZERO_CELSIUS
    }

    pub fn set_temperature(&self) -> f64 {
        self.set_temperature_c + ZERO_CELSIUS
    }

    /// Surface temperature above which the rubber decomposes [K].
    pub fn decomposition_temperature(&self) -> f64 {
        self.decomposition_temperature_c + ZERO_CELSIUS
    }

    /// Tires as after an out-lap with the pressures set hot: the surface at
    /// the optimum temperature, carcass and gas at the gas temperature that
    /// gives the optimum pressure. Grip factor exactly 1.
    pub fn warm(&self) -> ThermalState {
        let gas = self.gas_temperature_at(self.optimum_pressure_kpa * 1e3);
        ThermalState { surface: self.optimum_temperature(), carcass: gas, gas }
    }

    /// Gas temperature [K] at which the gauge pressure is `pressure` [Pa].
    pub fn gas_temperature_at(&self, pressure: f64) -> f64 {
        self.set_temperature() * (pressure + ATMOSPHERE) / (self.cold_pressure_kpa * 1e3 + ATMOSPHERE)
    }

    pub fn validate(&self) -> Result<(), String> {
        let checks = [
            (self.surface_heat_capacity > 0.0, "thermal.surface_heat_capacity must be > 0"),
            (self.carcass_heat_capacity > 0.0, "thermal.carcass_heat_capacity must be > 0"),
            (self.gas_heat_capacity > 0.0, "thermal.gas_heat_capacity must be > 0"),
            ((0.0..=1.0).contains(&self.slip_heat_share), "thermal.slip_heat_share must be in 0..=1"),
            ((0.0..=1.0).contains(&self.slip_heat_to_carcass), "thermal.slip_heat_to_carcass must be in 0..=1"),
            (self.surface_to_carcass >= 0.0, "thermal.surface_to_carcass must be >= 0"),
            (self.carcass_to_gas >= 0.0, "thermal.carcass_to_gas must be >= 0"),
            (self.gas_to_rim >= 0.0, "thermal.gas_to_rim must be >= 0"),
            (self.road_conductance >= 0.0, "thermal.road_conductance must be >= 0"),
            (self.surface_convection.iter().all(|&x| x >= 0.0), "thermal.surface_convection must be >= 0"),
            (self.carcass_convection.iter().all(|&x| x >= 0.0), "thermal.carcass_convection must be >= 0"),
            (self.cold_window > 0.0 && self.hot_window > 0.0, "thermal windows must be > 0"),
            ((0.0..1.0).contains(&self.window_grip_loss), "thermal.window_grip_loss must be in 0..1"),
            ((0.0..1.0).contains(&self.max_grip_loss), "thermal.max_grip_loss must be in 0..1"),
            ((0.0..1.0).contains(&self.pressure_grip_loss), "thermal.pressure_grip_loss must be in 0..1"),
            (self.cold_pressure_kpa > -100.0, "thermal.cold_pressure_kpa must be above vacuum"),
            (self.optimum_pressure_kpa > 0.0, "thermal.optimum_pressure_kpa must be > 0"),
            (self.set_temperature_c > -ZERO_CELSIUS, "thermal.set_temperature_c must be above absolute zero"),
            (self.decomposition_temperature_c > self.optimum_temperature_c, "thermal.decomposition_temperature_c must be above the optimum"),
            (self.decomposition_conductance >= 0.0, "thermal.decomposition_conductance must be >= 0"),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err((*msg).to_owned()),
            None => Ok(()),
        }
    }

    /// Gauge inflation pressure [Pa] at gas temperature `gas` [K]: constant
    /// volume, ideal gas, set to `cold_pressure_kpa` at `set_temperature_c`.
    pub fn pressure(&self, gas: f64) -> f64 {
        (self.cold_pressure_kpa * 1e3 + ATMOSPHERE) * gas / self.set_temperature() - ATMOSPHERE
    }

    /// Grip factor from surface temperature alone [-], 1 at the optimum.
    pub fn temperature_grip(&self, surface: f64) -> f64 {
        let d = surface - self.optimum_temperature();
        let window = if d < 0.0 { self.cold_window } else { self.hot_window };
        1.0 - (self.window_grip_loss * (d / window).powi(2)).min(self.max_grip_loss)
    }

    /// Grip factor from gauge pressure alone [-], 1 at the optimum.
    pub fn pressure_grip(&self, pressure: f64) -> f64 {
        let opt = self.optimum_pressure_kpa * 1e3;
        let rel = (pressure - opt) / opt / 0.2;
        1.0 - (self.pressure_grip_loss * rel * rel).min(self.max_grip_loss)
    }

    /// Grip factor (MF lambda_mu) for a tire in `state` [-].
    pub fn grip(&self, state: &ThermalState) -> f64 {
        self.temperature_grip(state.surface) * self.pressure_grip(self.pressure(state.gas))
    }

    /// The pressure part of [`Self::grip`] alone [-]: the grip factor of a
    /// tire whose friction law handles temperature itself.
    pub fn pressure_grip_of(&self, state: &ThermalState) -> f64 {
        self.pressure_grip(self.pressure(state.gas))
    }

    /// Surface and carcass conductances to the air [W/K] at `speed` [m/s].
    fn convection(&self, speed: f64) -> (f64, f64) {
        let v = speed.abs().powf(0.8);
        let [sa, sb] = self.surface_convection;
        let [ca, cb] = self.carcass_convection;
        (sa + sb * v, ca + cb * v)
    }

    /// Surface-to-road conductance [W/K] for `heat`.
    fn road(&self, heat: &HeatInput) -> f64 {
        if heat.fz <= 0.0 || heat.nominal_load <= 0.0 {
            0.0
        } else {
            self.road_conductance * heat.road_contact.unwrap_or_else(|| (heat.fz / heat.nominal_load).sqrt()).max(0.0)
        }
    }

    /// Slip heat into the surface and the carcass [W].
    fn slip_heat(&self, slip_power: f64) -> (f64, f64) {
        let tire = self.slip_heat_share * slip_power.max(0.0);
        (tire * (1.0 - self.slip_heat_to_carcass), tire * self.slip_heat_to_carcass)
    }

    /// Advance `state` by `dt`; returns where the heat went.
    pub fn step(&self, state: &mut ThermalState, heat: &HeatInput, ambient: &Ambient, dt: f64) -> HeatFlows {
        apex_core::profile_scope!("tire thermal");
        let (h_surface, h_carcass) = self.convection(heat.speed);
        let road = self.road(heat);
        let (to_surface, to_carcass) = self.slip_heat(heat.slip_power);
        let s = state;
        let links = [(self.surface_to_carcass, s.carcass), (h_surface, ambient.air), (road, ambient.road)];
        let mut surface = relax(s.surface, self.surface_heat_capacity, to_surface, &links, dt);
        // Decomposing above the onset (one-sided): the step again with the
        // smoke's sink when it starts or ends above it.
        let onset = self.decomposition_temperature();
        if surface > onset || s.surface > onset {
            let smoke = [links[0], links[1], links[2], (self.decomposition_conductance, onset)];
            surface = relax(s.surface, self.surface_heat_capacity, to_surface, &smoke, dt).max(surface.min(onset));
        }
        s.surface = surface;
        s.carcass = relax(
            s.carcass,
            self.carcass_heat_capacity,
            to_carcass + heat.rolling_power.max(0.0),
            &[(self.surface_to_carcass, s.surface), (self.carcass_to_gas, s.gas), (h_carcass, ambient.air)],
            dt,
        );
        s.gas = relax(s.gas, self.gas_heat_capacity, 0.0, &[(self.carcass_to_gas, s.carcass), (self.gas_to_rim, ambient.air)], dt);
        HeatFlows {
            slip_to_surface: to_surface,
            slip_to_carcass: to_carcass,
            rolling: heat.rolling_power.max(0.0),
            surface_to_air: h_surface * (s.surface - ambient.air),
            to_road: road * (s.surface - ambient.road),
            carcass_to_air: h_carcass * (s.carcass - ambient.air),
            to_rim: self.gas_to_rim * (s.gas - ambient.air),
            smoke: self.decomposition_conductance * (s.surface - onset).max(0.0),
        }
    }

    /// Steady state under constant `heat` (solves the three node balances
    /// exactly): what [`Self::step`] converges to.
    pub fn steady_state(&self, heat: &HeatInput, ambient: &Ambient) -> ThermalState {
        let free = self.steady_state_with(heat, ambient, 0.0);
        if free.surface > self.decomposition_temperature() {
            self.steady_state_with(heat, ambient, self.decomposition_conductance)
        } else {
            free
        }
    }

    /// [`Self::steady_state`] with the surface linked to the decomposition
    /// temperature by `smoke` [W/K].
    fn steady_state_with(&self, heat: &HeatInput, ambient: &Ambient, smoke: f64) -> ThermalState {
        let (h_surface, h_carcass) = self.convection(heat.speed);
        let road = self.road(heat);
        let (gsc, gcg, ggr) = (self.surface_to_carcass, self.carcass_to_gas, self.gas_to_rim);
        // Gas: T_g = (gcg T_c + ggr T_a) / (gcg + ggr) = a_g T_c + b_g.
        let (a_g, b_g) = if gcg + ggr > 0.0 { (gcg / (gcg + ggr), ggr * ambient.air / (gcg + ggr)) } else { (0.0, ambient.air) };
        // Surface: (gsc + hs + road) T_s = P_s + gsc T_c + hs T_a + road T_r.
        let (ps, pc) = self.slip_heat(heat.slip_power);
        let gs = gsc + h_surface + road + smoke;
        let (a_s, b_s) = (gsc / gs, (ps + h_surface * ambient.air + road * ambient.road + smoke * self.decomposition_temperature()) / gs);
        // Carcass: (gsc + gcg + hc) T_c = P_r + gsc T_s + gcg T_g + hc T_a.
        let lhs = gsc + gcg + h_carcass - gsc * a_s - gcg * a_g;
        let carcass = (pc + heat.rolling_power.max(0.0) + gsc * b_s + gcg * b_g + h_carcass * ambient.air) / lhs;
        ThermalState { surface: a_s * carcass + b_s, carcass, gas: a_g * carcass + b_g }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cornering() -> HeatInput {
        HeatInput { slip_power: 3000.0, rolling_power: 400.0, speed: 25.0, fz: 1500.0, nominal_load: 1500.0, road_contact: None }
    }

    fn run(t: &Thermal, mut s: ThermalState, heat: &HeatInput, seconds: f64, dt: f64) -> ThermalState {
        for _ in 0..(seconds / dt).round() as usize {
            t.step(&mut s, heat, &Ambient::default(), dt);
        }
        s
    }

    #[test]
    fn converges_to_the_exact_steady_state() {
        let t = Thermal::default();
        let amb = Ambient::default();
        let heat = cornering();
        let exact = t.steady_state(&heat, &amb);
        let s = run(&t, ThermalState::uniform(amb.air), &heat, 3600.0, 1e-3);
        for (a, b) in [(s.surface, exact.surface), (s.carcass, exact.carcass), (s.gas, exact.gas)] {
            assert!((a - b).abs() < 0.01, "{a} vs {b}");
        }
        // The gas sits between the carcass and the rim (air).
        assert!(exact.surface > exact.gas && exact.carcass > exact.gas && exact.gas > amb.air, "{exact:?}");
    }

    #[test]
    fn energy_balance_at_steady_state() {
        // What goes in (heat share + rolling) leaves through air, road and rim.
        let t = Thermal::default();
        let amb = Ambient::default();
        let heat = cornering();
        let s = t.steady_state(&heat, &amb);
        let (hs, hc) = t.convection(heat.speed);
        let out = hs * (s.surface - amb.air)
            + t.road(&heat) * (s.surface - amb.road)
            + hc * (s.carcass - amb.air)
            + t.gas_to_rim * (s.gas - amb.air);
        let inp = t.slip_heat_share * heat.slip_power + heat.rolling_power;
        assert!((out - inp).abs() < 1e-6 * inp, "{out} vs {inp}");
        // The brush's road contact replaces the sqrt(load) patch.
        let brush = HeatInput { road_contact: Some(0.4), ..heat };
        let s = t.steady_state(&brush, &amb);
        assert_eq!(t.road(&brush), 0.4 * t.road_conductance);
        let out = hs * (s.surface - amb.air) + t.road(&brush) * (s.surface - amb.road) + hc * (s.carcass - amb.air) + t.gas_to_rim * (s.gas - amb.air);
        assert!((out - inp).abs() < 1e-6 * inp, "{out} vs {inp}");
        // Less road contact: a hotter surface.
        assert!(s.surface > t.steady_state(&HeatInput { road_contact: Some(1.0), ..brush }, &amb).surface);
    }

    /// The flows a step reports balance at steady state: what came in
    /// left through the air, the road and the rim (APE-383's heat budget).
    #[test]
    fn heat_flows_balance_at_steady_state() {
        let t = Thermal::default();
        let amb = Ambient::default();
        let heat = cornering();
        let mut s = t.steady_state(&heat, &amb);
        let f = t.step(&mut s, &heat, &amb, 1e-3);
        let inp = f.slip_to_surface + f.slip_to_carcass + f.rolling;
        let out = f.surface_to_air + f.to_road + f.carcass_to_air + f.to_rim + f.smoke;
        assert!((inp - (t.slip_heat_share * heat.slip_power + heat.rolling_power)).abs() < 1e-9, "{f:?}");
        assert!((out - inp).abs() < 1e-3 * inp, "{out} vs {inp}: {f:?}");
        assert_eq!(f.smoke, 0.0);
    }

    #[test]
    fn step_rate_does_not_matter() {
        let t = Thermal::default();
        let heat = cornering();
        let start = ThermalState::uniform(Ambient::default().air);
        let fast = run(&t, start, &heat, 60.0, 1e-3);
        let slow = run(&t, start, &heat, 60.0, 1.0 / 360.0);
        let rise = fast.surface - start.surface;
        assert!((fast.surface - slow.surface).abs() < 0.01 * rise, "{fast:?} vs {slow:?}");
        assert!((fast.carcass - slow.carcass).abs() < 0.01 * (fast.carcass - start.carcass));
    }

    #[test]
    fn cools_to_ambient_faster_with_speed() {
        let t = Thermal::default();
        let amb = Ambient::default();
        let hot = ThermalState::uniform(t.optimum_temperature());
        let idle = HeatInput { nominal_load: 1500.0, ..Default::default() };
        let rolling = HeatInput { speed: 40.0, ..idle };
        let still = run(&t, hot, &idle, 30.0, 1e-3);
        let moving = run(&t, hot, &rolling, 30.0, 1e-3);
        assert!(moving.surface < still.surface && still.surface < hot.surface, "{moving:?} {still:?}");
        assert!(moving.carcass < still.carcass);
        let settled = run(&t, hot, &rolling, 20_000.0, 0.05);
        assert!((settled.carcass - amb.air).abs() < 0.01, "{settled:?}");
    }

    /// A burnout (APE-369): a spinning tire takes ~40 kW of slip heat at a
    /// standstill. Without the decomposition sink its surface would settle
    /// near 1000 degC; with it, it smokes a few kelvin over the onset (also
    /// in the exact steady state), the same at 1 kHz and 360 Hz, and cools
    /// from there by the ordinary links once the slip stops.
    #[test]
    fn a_burnout_smokes_at_the_decomposition_temperature() {
        let t = Thermal::default();
        let amb = Ambient::default();
        let burnout = HeatInput { slip_power: 70_000.0, rolling_power: 0.0, speed: 0.0, fz: 1500.0, nominal_load: 1500.0, road_contact: None };
        let onset = t.decomposition_temperature();
        let without = Thermal { decomposition_conductance: 0.0, ..t }.steady_state(&burnout, &amb);
        assert!(without.surface > onset + 500.0, "{without:?}");
        let exact = t.steady_state(&burnout, &amb);
        assert!(exact.surface > onset && exact.surface < onset + 25.0, "{:.1} degC", exact.surface - ZERO_CELSIUS);
        // Stepped, 40 s of it (the carcass takes minutes to settle): over
        // the onset within seconds, never far past it, alike at both rates.
        let start = ThermalState::uniform(amb.air);
        let (fast, slow) = (run(&t, start, &burnout, 40.0, 1e-3), run(&t, start, &burnout, 40.0, 1.0 / 360.0));
        assert!((fast.surface - slow.surface).abs() < 0.5 && (fast.carcass - slow.carcass).abs() < 0.5, "{fast:?} vs {slow:?}");
        for seconds in [10.0, 40.0] {
            let s = run(&t, start, &burnout, seconds, 1e-3);
            assert!(s.surface > onset && s.surface < onset + 25.0, "{seconds} s: {s:?}");
        }
        // The slip stops: the surface falls below the onset as before.
        let idle = HeatInput { slip_power: 0.0, ..burnout };
        let cooled = run(&t, fast, &idle, 30.0, 1e-3);
        assert!(cooled.surface < onset - 50.0, "{cooled:?}");
        // Cornering never reaches it: nothing changes there.
        let heat = cornering();
        assert_eq!(t.steady_state(&heat, &amb), Thermal { decomposition_conductance: 0.0, ..t }.steady_state(&heat, &amb));
    }

    #[test]
    fn pressure_follows_the_ideal_gas_law() {
        let t = Thermal::default();
        assert!((t.pressure(t.set_temperature()) - 140e3).abs() < 1e-6);
        // 20 -> 60 degC: absolute pressure up by 333.15 / 293.15.
        let hot = t.pressure(60.0 + ZERO_CELSIUS);
        let expected = (140e3 + ATMOSPHERE) * (333.15 / 293.15) - ATMOSPHERE;
        assert!((hot - expected).abs() < 1e-6, "{hot}");
        assert!((hot - 140e3 - 32.9e3).abs() < 0.1e3, "+{:.1} kPa", (hot - 140e3) / 1e3);
    }

    #[test]
    fn grip_window() {
        let t = Thermal::default();
        let opt = t.optimum_temperature();
        assert_eq!(t.temperature_grip(opt), 1.0);
        assert!((t.temperature_grip(opt - 50.0) - 0.95).abs() < 1e-12);
        assert!((t.temperature_grip(opt + 35.0) - 0.95).abs() < 1e-12);
        assert!(t.temperature_grip(opt + 20.0) > 0.95 && t.temperature_grip(opt + 20.0) < 1.0);
        // Capped, and monotonic away from the optimum on both sides.
        assert!((t.temperature_grip(opt + 500.0) - 0.92).abs() < 1e-12);
        assert!((t.temperature_grip(opt - 500.0) - 0.92).abs() < 1e-12);
        let mut last = 1.0;
        for d in 1..200 {
            let g = t.temperature_grip(opt - f64::from(d));
            assert!(g <= last);
            last = g;
        }
        // Pressure: 2 % off at 20 % off the optimum, none at it.
        assert_eq!(t.pressure_grip(165e3), 1.0);
        assert!((t.pressure_grip(165e3 * 1.2) - 0.98).abs() < 1e-12);
        // A cold tire at 20 degC: surface window and low pressure together.
        let cold = t.grip(&ThermalState::uniform(t.set_temperature()));
        assert!((0.94..0.96).contains(&cold), "{cold}");
        // Warm: exactly at both optima.
        let warm = t.warm();
        assert!((t.pressure(warm.gas) - 165e3).abs() < 1e-6);
        assert!((t.grip(&warm) - 1.0).abs() < 1e-12);
    }
}
