#![deny(clippy::disallowed_types)]

use apex_core::fmath::PortableMath;
use serde::Deserialize;

const ZERO_CELSIUS: f64 = 273.15;

const KELVIN_PER_EV: f64 = 11_604.518;

const COLD_MEMORY: f64 = 12.0;

const GRIP_SPEED: f64 = 2.0;

const FLASH_STEPS: usize = 8;
const FLASH_RELAXATION: f64 = 0.7;

fn default_wlf_c() -> f64 {
    17.44
}
fn default_wlf_t1() -> f64 {
    51.6
}
fn default_adhesion_c() -> f64 {
    0.17
}
fn default_flash_pressure_exponent() -> f64 {
    1.0
}
fn default_diameter() -> f64 {
    1e-3
}
fn default_flash_distance() -> f64 {
    0.2e-3
}
fn default_density() -> f64 {
    1500.0
}
fn default_heat_capacity() -> f64 {
    1500.0
}
fn default_conductivity() -> f64 {
    0.3
}
fn default_min_speed() -> f64 {
    1e-3
}
fn default_reference_pressure() -> f64 {
    100.0
}
fn default_reference_speed() -> f64 {
    20.0
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FrictionLaw {
    pub glass_temperature_c: f64,
    #[serde(default = "default_wlf_c")]
    pub wlf_c: f64,
    #[serde(default = "default_wlf_t1")]
    pub wlf_t1: f64,
    #[serde(default)]
    pub activation_energy_ev: f64,
    pub adhesion_log_speed: f64,
    #[serde(default = "default_adhesion_c")]
    pub adhesion_c: f64,
    pub hysteresis_log_speed: f64,
    pub hysteresis_width: f64,
    #[serde(default)]
    pub hysteresis_glassy_width: Option<f64>,
    pub hysteresis_share: f64,
    #[serde(default)]
    pub hysteresis_glassy_level: f64,
    pub flash_contact_fraction: f64,
    #[serde(default = "default_flash_pressure_exponent")]
    pub flash_pressure_exponent: f64,
    #[serde(default = "default_diameter")]
    pub macroasperity_diameter: f64,
    #[serde(default = "default_flash_distance")]
    pub flash_distance: f64,
    #[serde(default = "default_density")]
    pub density: f64,
    #[serde(default = "default_heat_capacity")]
    pub specific_heat: f64,
    #[serde(default = "default_conductivity")]
    pub conductivity: f64,
    pub contact_width: f64,
    #[serde(default)]
    pub pressure_sensitivity: f64,
    #[serde(default = "default_reference_pressure")]
    pub reference_pressure_kpa: f64,
    #[serde(default = "default_min_speed")]
    pub min_sliding_speed: f64,
    pub reference_temperature_c: f64,
    #[serde(default = "default_reference_speed")]
    pub reference_speed: f64,
}

impl FrictionLaw {
    pub fn validate(&self) -> Result<(), String> {
        let checks = [
            (self.wlf_c > 0.0 && self.wlf_t1 > 0.0, "brush.friction WLF constants must be > 0"),
            (
                self.activation_energy_ev == 0.0 || self.arrhenius_crossover().is_some(),
                "brush.friction.activation_energy_ev must be 0 or high enough that the Arrhenius shift takes over from the WLF above T_g",
            ),
            (self.adhesion_c > 0.0, "brush.friction.adhesion_c must be > 0"),
            (self.hysteresis_width > 0.0, "brush.friction.hysteresis_width must be > 0"),
            (self.hysteresis_glassy_width.is_none_or(|w| w > 0.0), "brush.friction.hysteresis_glassy_width must be > 0"),
            ((0.0..=1.0).contains(&self.hysteresis_share), "brush.friction.hysteresis_share must be in 0..=1"),
            ((0.0..1.0).contains(&self.hysteresis_glassy_level), "brush.friction.hysteresis_glassy_level must be in 0..1"),
            (self.flash_contact_fraction > 0.0 && self.flash_contact_fraction <= 1.0, "brush.friction.flash_contact_fraction must be in (0, 1]"),
            ((0.0..=1.0).contains(&self.flash_pressure_exponent), "brush.friction.flash_pressure_exponent must be in 0..=1"),
            (self.macroasperity_diameter > 0.0, "brush.friction.macroasperity_diameter must be > 0"),
            (self.flash_distance > 0.0, "brush.friction.flash_distance must be > 0"),
            (self.density > 0.0 && self.specific_heat > 0.0 && self.conductivity > 0.0, "brush.friction rubber properties must be > 0"),
            (self.contact_width > 0.0, "brush.friction.contact_width must be > 0"),
            (self.pressure_sensitivity >= 0.0, "brush.friction.pressure_sensitivity must be >= 0"),
            (self.reference_pressure_kpa > 0.0, "brush.friction.reference_pressure_kpa must be > 0"),
            (self.min_sliding_speed > 0.0, "brush.friction.min_sliding_speed must be > 0"),
            (self.reference_speed > 0.0, "brush.friction.reference_speed must be > 0"),
            (self.reference_temperature_c > self.glass_temperature_c, "brush.friction.reference_temperature_c must be above the glass transition"),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err((*msg).to_owned()),
            None => Ok(()),
        }
    }

    pub fn reference_temperature(&self) -> f64 {
        self.reference_temperature_c + ZERO_CELSIUS
    }

    pub fn glass_temperature(&self) -> f64 {
        self.glass_temperature_c + ZERO_CELSIUS
    }

    pub fn log_shift(&self, temperature: f64) -> f64 {
        self.shift().at(temperature)
    }

    pub fn shift(&self) -> Shift {
        let tg = self.glass_temperature();
        let (c, t1) = (self.wlf_c, self.wlf_t1);
        match self.arrhenius_crossover() {
            Some(dx) => {
                let b = self.arrhenius_slope();
                Shift { tg, c, t1, crossover: dx, arrhenius: -c * dx / (t1 + dx) - b / (tg + dx), b }
            }
            None => Shift { tg, c, t1, crossover: f64::INFINITY, arrhenius: 0.0, b: 0.0 },
        }
    }

    fn arrhenius_slope(&self) -> f64 {
        self.activation_energy_ev * KELVIN_PER_EV / std::f64::consts::LN_10
    }

    pub fn arrhenius_crossover(&self) -> Option<f64> {
        if self.activation_energy_ev <= 0.0 {
            return None;
        }
        let r = (self.wlf_c * self.wlf_t1 / self.arrhenius_slope()).sqrt();
        let d = (r * self.glass_temperature() - self.wlf_t1) / (1.0 - r);
        (r < 1.0 && d > 0.0).then_some(d)
    }

    pub fn hysteresis(&self, x: f64) -> f64 {
        let dx = x - self.hysteresis_log_speed;
        if dx > 0.0 {
            let h = dx / self.hysteresis_glassy_width.unwrap_or(self.hysteresis_width);
            self.hysteresis_glassy_level + (1.0 - self.hysteresis_glassy_level) * (-0.5 * h * h).pexp()
        } else {
            let h = dx / self.hysteresis_width;
            (-0.5 * h * h).pexp()
        }
    }

    pub fn adhesion(&self, x: f64) -> f64 {
        let a = x - self.adhesion_log_speed;
        (-self.adhesion_c * a * a).pexp()
    }

    pub fn master(&self, x: f64) -> f64 {
        self.hysteresis_share * self.hysteresis(x) + (1.0 - self.hysteresis_share) * self.adhesion(x)
    }

    fn flashed(&self, shift: &Shift, log_speed: f64, temperature: f64, rise: f64) -> f64 {
        let w = self.hysteresis_share;
        w * self.hysteresis(log_speed + shift.at(temperature)) + (1.0 - w) * self.adhesion(log_speed + shift.at(temperature + rise))
    }

    pub fn temperature_grip(&self, temperature: f64, mu_scale: f64) -> f64 {
        let rise = self.flash_per_stress(GRIP_SPEED) * mu_scale * self.reference_pressure_kpa * 1e3 / self.flash_contact_fraction;
        let (x, shift) = (GRIP_SPEED.plog10(), self.shift());
        self.flashed(&shift, x, temperature, rise) / self.flashed(&shift, x, self.reference_temperature(), rise)
    }

    pub fn curve(&self, speed: f64, temperature: f64) -> f64 {
        self.master(speed.max(self.min_sliding_speed).plog10() + self.log_shift(temperature))
    }

    pub fn flash_per_stress(&self, speed: f64) -> f64 {
        const H: f64 = 1e-9;
        let v = speed.max(0.0);
        let d = self.macroasperity_diameter;
        let diffusivity = self.conductivity / (self.density * self.specific_heat);
        let (jd, jh) = (v * d / diffusivity, v * H / diffusivity);
        v * d / self.conductivity / (1.0 + 0.39 * jd + jh * jh).sqrt()
    }

    pub fn flash_pressure(&self, pressure: f64) -> f64 {
        let beta = self.flash_pressure_exponent;
        if beta == 1.0 {
            pressure
        } else if beta == 0.0 {
            self.reference_pressure_kpa * 1e3
        } else {
            let p_ref = self.reference_pressure_kpa * 1e3;
            p_ref * (pressure.max(0.0) / p_ref).ppowf(beta)
        }
    }

    pub fn pressure_factor(&self, pressure: f64) -> f64 {
        if self.pressure_sensitivity == 0.0 || pressure <= 0.0 {
            1.0
        } else {
            (pressure / (self.reference_pressure_kpa * 1e3)).ppowf(-self.pressure_sensitivity)
        }
    }

    pub fn at(&self, speed: f64, temperature: f64, pressure: f64, mu_scale: f64) -> FrictionStep {
        let v = speed.max(self.min_sliding_speed);
        let log_speed = v.plog10();
        let flash = self.flash_per_stress(v) * mu_scale / self.flash_contact_fraction;
        let shift = self.shift();
        let cold = self.master(log_speed + shift.at(temperature));
        let pf = self.pressure_factor(pressure);
        let k = flash * self.flash_pressure(pressure) * pf;
        let g = |rise: f64| self.flashed(&shift, log_speed, temperature, rise);
        let (mut rise, mut m) = (0.0, cold);
        for _ in 0..FLASH_STEPS {
            rise += FLASH_RELAXATION * (k * m - rise);
            m = g(rise);
        }
        let hysteresis = self.hysteresis_share * self.hysteresis(log_speed + shift.at(temperature));
        FrictionStep { law: *self, shift, log_speed, temperature, cold, hysteresis, flash_rise: flash * m, mean_pressure: pressure, pressure_factor: pf }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Shift {
    tg: f64,
    c: f64,
    t1: f64,
    crossover: f64,
    arrhenius: f64,
    b: f64,
}

impl Shift {
    pub fn at(&self, temperature: f64) -> f64 {
        let d = (temperature - self.tg).max(-0.5 * self.t1);
        if d > self.crossover { self.arrhenius + self.b / (self.tg + d) } else { -self.c * d / (self.t1 + d) }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct FrictionStep {
    law: FrictionLaw,
    shift: Shift,
    log_speed: f64,
    temperature: f64,
    cold: f64,
    hysteresis: f64,
    flash_rise: f64,
    mean_pressure: f64,
    pressure_factor: f64,
}

impl FrictionStep {
    pub fn cell(&self, pressure: f64, slid: f64) -> f64 {
        if slid <= 0.0 { self.cold_cell() } else { self.blend(self.hot_at(pressure), slid) }
    }

    pub fn hot_at(&self, pressure: f64) -> f64 {
        let law = &self.law;
        let pf = self.pressure_factor;
        let rise = self.flash_rise * law.flash_pressure(pressure) * pf;
        pf * (self.hysteresis + (1.0 - law.hysteresis_share) * law.adhesion(self.log_speed + self.shift.at(self.temperature + rise)))
    }

    pub fn blend(&self, hot: f64, slid: f64) -> f64 {
        let memory = slid / self.law.flash_distance;
        if memory <= 0.0 {
            self.cold_cell()
        } else if memory >= COLD_MEMORY {
            hot
        } else {
            hot + (self.cold_cell() - hot) * (-memory).pexp()
        }
    }

    pub fn hot_table(&self, top: f64) -> HotTable {
        let step = top.max(1.0) / (HOT_NODES - 1) as f64;
        let mut values = [0.0; HOT_NODES];
        if self.law.flash_pressure_exponent == 0.0 {
            values = [self.hot_at(self.mean_pressure); HOT_NODES];
        } else {
            for (i, v) in values.iter_mut().enumerate() {
                *v = self.hot_at(step * i as f64);
            }
        }
        HotTable { step, values }
    }

    pub fn cold(&self) -> f64 {
        self.cold
    }

    pub fn cold_cell(&self) -> f64 {
        self.cold * self.pressure_factor
    }

    pub fn hot(&self) -> f64 {
        self.cell(self.mean_pressure, f64::INFINITY)
    }

    pub fn mean_flash_temperature(&self) -> f64 {
        self.flash_rise * self.law.flash_pressure(self.mean_pressure) * self.pressure_factor
    }
}

const HOT_NODES: usize = 7;

#[derive(Debug, Clone, Copy)]
pub struct HotTable {
    step: f64,
    values: [f64; HOT_NODES],
}

impl HotTable {
    pub fn at(&self, pressure: f64) -> f64 {
        let p = (pressure / self.step).clamp(0.0, (HOT_NODES - 1) as f64);
        let i = (p as usize).min(HOT_NODES - 2);
        let f = p - i as f64;
        self.values[i] + (self.values[i + 1] - self.values[i]) * f
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    pub(crate) fn law() -> FrictionLaw {
        FrictionLaw {
            glass_temperature_c: -20.8,
            wlf_c: 17.44,
            wlf_t1: 51.6,
            activation_energy_ev: 1.0,
            adhesion_log_speed: -11.92,
            adhesion_c: 0.17,
            hysteresis_log_speed: -10.82,
            hysteresis_width: 2.3,
            hysteresis_glassy_width: Some(1.2),
            hysteresis_share: 0.6,
            hysteresis_glassy_level: 0.47,
            flash_contact_fraction: 0.19,
            flash_pressure_exponent: 0.0,
            macroasperity_diameter: 1e-3,
            flash_distance: 0.2e-3,
            density: 1500.0,
            specific_heat: 1500.0,
            conductivity: 0.3,
            contact_width: 0.152,
            pressure_sensitivity: 0.44,
            reference_pressure_kpa: 105.0,
            min_sliding_speed: 1e-3,
            reference_temperature_c: 65.0,
            reference_speed: 20.0,
        }
    }

    #[test]
    fn wlf_shift() {
        let l = FrictionLaw { activation_energy_ev: 0.0, ..law() };
        assert_eq!(l.arrhenius_crossover(), None);
        let tg = l.glass_temperature();
        assert_eq!(l.log_shift(tg), 0.0);
        assert!((l.log_shift(tg + 1e6) + l.wlf_c).abs() < 1e-3);
        let slope = |t: f64| l.log_shift(t) - l.log_shift(t + 1.0);
        assert!(slope(tg + 40.0) > 2.0 * slope(tg + 120.0));
    }

    #[test]
    fn arrhenius_above_the_wlf_range() {
        let l = law();
        let wlf = FrictionLaw { activation_energy_ev: 0.0, ..l };
        let tg = l.glass_temperature();
        let dx = l.arrhenius_crossover().expect("a crossover");
        assert!((90.0..100.0).contains(&dx), "{dx} K above T_g");
        let tx = tg + dx;
        assert_eq!(l.log_shift(tx - 1.0), wlf.log_shift(tx - 1.0));
        let slope = |law: &FrictionLaw, t: f64| (law.log_shift(t - 1e-3) - law.log_shift(t + 1e-3)) / 2e-3;
        assert!((slope(&l, tx - 1e-2) / slope(&l, tx + 1e-2) - 1.0).abs() < 1e-3);
        assert!((l.log_shift(tx + 1e-6) - l.log_shift(tx - 1e-6)).abs() < 1e-6);
        let t = tg + 200.0;
        let arrhenius = KELVIN_PER_EV / std::f64::consts::LN_10 / (t * t);
        assert!((slope(&l, t) / arrhenius - 1.0).abs() < 1e-4, "{} vs {arrhenius}", slope(&l, t));
        assert!(slope(&l, t) > 1.5 * slope(&wlf, t));
        assert!(FrictionLaw { activation_energy_ev: 0.1, ..l }.validate().is_err());
    }

    #[test]
    fn flash_temperature() {
        let l = law();
        let k = l.flash_per_stress(1.0);
        let tau = 40.0 / k;
        assert!((0.4e6..0.9e6).contains(&tau), "{tau} Pa for 40 K at 1 m/s");
        let slow = 1e-8;
        assert!((l.flash_per_stress(slow) / (slow * 1e-3 / 0.3) - 1.0).abs() < 1e-3);
        let r = l.flash_per_stress(16.0) / l.flash_per_stress(1.0);
        assert!((r - 4.0).abs() < 0.1, "{r}");
    }

    #[test]
    fn hot_friction_is_self_consistent() {
        let l = FrictionLaw { pressure_sensitivity: 0.0, flash_pressure_exponent: 1.0, ..law() };
        let (v, t, p, scale) = (2.0, 65.0 + ZERO_CELSIUS, 1.2e5, 1.5);
        let s = l.at(v, t, p, scale);
        let hot = s.hot();
        let rise = l.flash_per_stress(v) * scale * hot * p / l.flash_contact_fraction;
        assert!((s.mean_flash_temperature() - rise).abs() < 1e-3 * rise, "{} vs {rise}", s.mean_flash_temperature());
        let x = |t: f64| v.plog10() + l.log_shift(t);
        let w = l.hysteresis_share;
        assert!((hot - (w * l.hysteresis(x(t)) + (1.0 - w) * l.adhesion(x(t + rise)))).abs() < 1e-5);
        assert!((s.cold() - l.curve(v, t)).abs() < 1e-12);
        assert!(rise > 30.0, "{rise} K");
        assert_eq!(s.cell(p, 0.0), s.cold());
        assert!((s.cell(p, 5e-3) - hot).abs() < 1e-9);
        let e = s.cell(p, l.flash_distance);
        assert!((e - (hot + (s.cold() - hot) / std::f64::consts::E)).abs() < 1e-12);
        let table = s.hot_table(1.5e5);
        for i in 0..=150 {
            let q = 1e3 * i as f64;
            let tol = if i % 25 == 0 { 1e-12 } else { 1e-2 };
            assert!((table.at(q) / s.hot_at(q) - 1.0).abs() < tol, "{q} Pa: {} vs {}", table.at(q), s.hot_at(q));
        }
        let l0 = FrictionLaw { flash_pressure_exponent: 0.0, ..l };
        let s0 = l0.at(v, t, p, scale);
        let rise0 = l0.flash_per_stress(v) * scale * s0.hot() * l0.reference_pressure_kpa * 1e3 / l0.flash_contact_fraction;
        assert!((s0.mean_flash_temperature() / rise0 - 1.0).abs() < 1e-3, "{} vs {rise0}", s0.mean_flash_temperature());
        assert_eq!(s0.hot_at(1e4), s0.hot_at(2e5));
    }

    #[test]
    fn pressure_factor() {
        let mut l = FrictionLaw { pressure_sensitivity: 0.0, ..law() };
        assert_eq!(l.pressure_factor(2e5), 1.0);
        l.pressure_sensitivity = 0.1;
        assert!((l.pressure_factor(2e5) - (2e5 / 1.05e5f64).ppowf(-0.1)).abs() < 1e-12);
        assert!(l.validate().is_ok());
        assert!(FrictionLaw { flash_contact_fraction: 0.0, ..l }.validate().is_err());
        assert!(FrictionLaw { hysteresis_share: 1.5, ..l }.validate().is_err());
    }
}
