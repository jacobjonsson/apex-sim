#![deny(clippy::disallowed_types)]

use apex_core::fmath::PortableMath;
use serde::Deserialize;

pub const ZERO_CELSIUS: f64 = 273.15;
pub const ATMOSPHERE: f64 = 101_325.0;

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Thermal {
    pub surface_heat_capacity: f64,
    pub carcass_heat_capacity: f64,
    pub gas_heat_capacity: f64,
    pub slip_heat_share: f64,
    pub slip_heat_to_carcass: f64,
    pub surface_to_carcass: f64,
    pub carcass_to_gas: f64,
    pub gas_to_rim: f64,
    pub road_conductance: f64,
    pub surface_convection: [f64; 2],
    pub carcass_convection: [f64; 2],
    pub optimum_temperature_c: f64,
    pub cold_window: f64,
    pub hot_window: f64,
    pub window_grip_loss: f64,
    pub max_grip_loss: f64,
    pub cold_pressure_kpa: f64,
    pub set_temperature_c: f64,
    pub optimum_pressure_kpa: f64,
    pub pressure_grip_loss: f64,
    pub decomposition_temperature_c: f64,
    pub decomposition_conductance: f64,
}

impl Default for Thermal {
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
    fn default() -> Self {
        Self::from_celsius(20.0, 25.0)
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HeatInput {
    pub slip_power: f64,
    pub rolling_power: f64,
    pub speed: f64,
    pub fz: f64,
    pub nominal_load: f64,
    pub road_contact: Option<f64>,
}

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

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalState {
    pub surface: f64,
    pub carcass: f64,
    pub gas: f64,
}

impl ThermalState {
    pub fn uniform(t: f64) -> Self {
        Self { surface: t, carcass: t, gas: t }
    }
}

fn relax(t: f64, capacity: f64, power: f64, links: &[(f64, f64)], dt: f64) -> f64 {
    let g: f64 = links.iter().map(|l| l.0).sum();
    if g <= 0.0 {
        return t + power * dt / capacity;
    }
    let target = (power + links.iter().map(|(gj, tj)| gj * tj).sum::<f64>()) / g;
    target + (t - target) * (-g * dt / capacity).pexp()
}

impl Thermal {
    pub fn optimum_temperature(&self) -> f64 {
        self.optimum_temperature_c + ZERO_CELSIUS
    }

    pub fn set_temperature(&self) -> f64 {
        self.set_temperature_c + ZERO_CELSIUS
    }

    pub fn decomposition_temperature(&self) -> f64 {
        self.decomposition_temperature_c + ZERO_CELSIUS
    }

    pub fn warm(&self) -> ThermalState {
        let gas = self.gas_temperature_at(self.optimum_pressure_kpa * 1e3);
        ThermalState { surface: self.optimum_temperature(), carcass: gas, gas }
    }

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

    pub fn pressure(&self, gas: f64) -> f64 {
        (self.cold_pressure_kpa * 1e3 + ATMOSPHERE) * gas / self.set_temperature() - ATMOSPHERE
    }

    pub fn temperature_grip(&self, surface: f64) -> f64 {
        let d = surface - self.optimum_temperature();
        let window = if d < 0.0 { self.cold_window } else { self.hot_window };
        1.0 - (self.window_grip_loss * (d / window).powi(2)).min(self.max_grip_loss)
    }

    pub fn pressure_grip(&self, pressure: f64) -> f64 {
        let opt = self.optimum_pressure_kpa * 1e3;
        let rel = (pressure - opt) / opt / 0.2;
        1.0 - (self.pressure_grip_loss * rel * rel).min(self.max_grip_loss)
    }

    pub fn grip(&self, state: &ThermalState) -> f64 {
        self.temperature_grip(state.surface) * self.pressure_grip(self.pressure(state.gas))
    }

    pub fn pressure_grip_of(&self, state: &ThermalState) -> f64 {
        self.pressure_grip(self.pressure(state.gas))
    }

    fn convection(&self, speed: f64) -> (f64, f64) {
        let v = speed.abs().ppowf(0.8);
        let [sa, sb] = self.surface_convection;
        let [ca, cb] = self.carcass_convection;
        (sa + sb * v, ca + cb * v)
    }

    fn road(&self, heat: &HeatInput) -> f64 {
        if heat.fz <= 0.0 || heat.nominal_load <= 0.0 {
            0.0
        } else {
            self.road_conductance * heat.road_contact.unwrap_or_else(|| (heat.fz / heat.nominal_load).sqrt()).max(0.0)
        }
    }

    fn slip_heat(&self, slip_power: f64) -> (f64, f64) {
        let tire = self.slip_heat_share * slip_power.max(0.0);
        (tire * (1.0 - self.slip_heat_to_carcass), tire * self.slip_heat_to_carcass)
    }

    pub fn step(&self, state: &mut ThermalState, heat: &HeatInput, ambient: &Ambient, dt: f64) -> HeatFlows {
        apex_core::profile_scope!("tire thermal");
        let (h_surface, h_carcass) = self.convection(heat.speed);
        let road = self.road(heat);
        let (to_surface, to_carcass) = self.slip_heat(heat.slip_power);
        let s = state;
        let links = [(self.surface_to_carcass, s.carcass), (h_surface, ambient.air), (road, ambient.road)];
        let mut surface = relax(s.surface, self.surface_heat_capacity, to_surface, &links, dt);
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

    pub fn steady_state(&self, heat: &HeatInput, ambient: &Ambient) -> ThermalState {
        let free = self.steady_state_with(heat, ambient, 0.0);
        if free.surface > self.decomposition_temperature() {
            self.steady_state_with(heat, ambient, self.decomposition_conductance)
        } else {
            free
        }
    }

    fn steady_state_with(&self, heat: &HeatInput, ambient: &Ambient, smoke: f64) -> ThermalState {
        let (h_surface, h_carcass) = self.convection(heat.speed);
        let road = self.road(heat);
        let (gsc, gcg, ggr) = (self.surface_to_carcass, self.carcass_to_gas, self.gas_to_rim);
        let (a_g, b_g) = if gcg + ggr > 0.0 { (gcg / (gcg + ggr), ggr * ambient.air / (gcg + ggr)) } else { (0.0, ambient.air) };
        let (ps, pc) = self.slip_heat(heat.slip_power);
        let gs = gsc + h_surface + road + smoke;
        let (a_s, b_s) = (gsc / gs, (ps + h_surface * ambient.air + road * ambient.road + smoke * self.decomposition_temperature()) / gs);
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
        assert!(exact.surface > exact.gas && exact.carcass > exact.gas && exact.gas > amb.air, "{exact:?}");
    }

    #[test]
    fn energy_balance_at_steady_state() {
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
        let brush = HeatInput { road_contact: Some(0.4), ..heat };
        let s = t.steady_state(&brush, &amb);
        assert_eq!(t.road(&brush), 0.4 * t.road_conductance);
        let out = hs * (s.surface - amb.air) + t.road(&brush) * (s.surface - amb.road) + hc * (s.carcass - amb.air) + t.gas_to_rim * (s.gas - amb.air);
        assert!((out - inp).abs() < 1e-6 * inp, "{out} vs {inp}");
        assert!(s.surface > t.steady_state(&HeatInput { road_contact: Some(1.0), ..brush }, &amb).surface);
    }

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
        let start = ThermalState::uniform(amb.air);
        let (fast, slow) = (run(&t, start, &burnout, 40.0, 1e-3), run(&t, start, &burnout, 40.0, 1.0 / 360.0));
        assert!((fast.surface - slow.surface).abs() < 0.5 && (fast.carcass - slow.carcass).abs() < 0.5, "{fast:?} vs {slow:?}");
        for seconds in [10.0, 40.0] {
            let s = run(&t, start, &burnout, seconds, 1e-3);
            assert!(s.surface > onset && s.surface < onset + 25.0, "{seconds} s: {s:?}");
        }
        let idle = HeatInput { slip_power: 0.0, ..burnout };
        let cooled = run(&t, fast, &idle, 30.0, 1e-3);
        assert!(cooled.surface < onset - 50.0, "{cooled:?}");
        let heat = cornering();
        assert_eq!(t.steady_state(&heat, &amb), Thermal { decomposition_conductance: 0.0, ..t }.steady_state(&heat, &amb));
    }

    #[test]
    fn pressure_follows_the_ideal_gas_law() {
        let t = Thermal::default();
        assert!((t.pressure(t.set_temperature()) - 140e3).abs() < 1e-6);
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
        assert!((t.temperature_grip(opt + 500.0) - 0.92).abs() < 1e-12);
        assert!((t.temperature_grip(opt - 500.0) - 0.92).abs() < 1e-12);
        let mut last = 1.0;
        for d in 1..200 {
            let g = t.temperature_grip(opt - f64::from(d));
            assert!(g <= last);
            last = g;
        }
        assert_eq!(t.pressure_grip(165e3), 1.0);
        assert!((t.pressure_grip(165e3 * 1.2) - 0.98).abs() < 1e-12);
        let cold = t.grip(&ThermalState::uniform(t.set_temperature()));
        assert!((0.94..0.96).contains(&cold), "{cold}");
        let warm = t.warm();
        assert!((t.pressure(warm.gas) - 165e3).abs() < 1e-6);
        assert!((t.grip(&warm) - 1.0).abs() < 1e-12);
    }
}
