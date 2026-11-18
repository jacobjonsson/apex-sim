//! Rubber friction law for the brush's elements (APE-168, APE-207).
//!
//! The brush's constant mu becomes a local friction coefficient that depends
//! on the sliding speed, the rubber temperature and how far the element has
//! slid (Persson 2006; Persson & Xu 2025):
//!
//! ```text
//!   mu(v, T) = mu_scale [ w G_h(x(T)) + (1 - w) G_a(x(T + dT)) ],   x(T) = log10(a_T(T) v)
//!   G_h(x)   = exp(-(x - x_h)^2 / (2 s_h^2))          hysteresis (viscoelastic)
//!   G_a(x)   = exp(-c (x - x_a)^2)                     adhesion (Persson's log-Gaussian)
//!   log10 a_T(T) = -C (T - T_g) / (T_1 + T - T_g)     WLF, reference T_g, up to T_g + d_x
//!                = WLF(T_g + d_x) + b (1/T - 1/(T_g + d_x))   above (Arrhenius)
//! ```
//!
//! x is the sliding speed reduced to the glass transition temperature T_g:
//! a warmer compound behaves as if sliding slower. Both terms are bells in
//! x, so friction against temperature at a fixed speed is a window, and
//! because the WLF shift spends more decades per kelvin close to T_g, the
//! window falls off more steeply on the cold (glassy) side. T_g is the
//! compound's knob: it places the window. Above the glassy side's peak the
//! hysteresis falls to a glassy level instead of to zero (glassy rubber
//! still grips).
//!
//! # Two temperatures (APE-207)
//!
//! The two terms act at different depths. Hysteresis is the bulk rubber
//! deformed by the road's texture, down to about the texture's size (0.1 to
//! 1 mm); adhesion acts in the asperity contacts themselves. The flash heat
//! made in a contact diffuses only sqrt(D d / v) ~ 7 um into the rubber in
//! the time d / v the contact lasts (D ~ 1e-7 m^2/s, d ~ 1 mm, v ~ 2 m/s),
//! so the hysteresis sees the tread surface's temperature T and the
//! adhesion the flash temperature T + dT (Persson 2006: at the largest
//! scales the flash rise is a few kelvin, at the asperity scale ~80 K).
//!
//! # Shift far above T_g
//!
//! The WLF form holds from T_g to about T_g + 100 K (Ferry; Persson & Xu
//! 2025: "only over a limited temperature range"); the flash-heated contacts
//! run well above that. With an activation energy E_a the shift turns
//! Arrhenius, b = E_a / (k_B ln 10), where its slope in temperature matches
//! the WLF's (d_x ~ 96 K above T_g at 1 eV, Persson & Xu's friction
//! activation energy), so it and its slope are continuous; it falls with
//! temperature faster than the WLF's tail there, which is what lets the
//! flash temperature lower the friction at high sliding speed.
//!
//! # Flash heating
//!
//! A sliding element heats its own surface far above the tread's (the
//! `thermal` surface node, ~0.5 mm deep): Persson's flash temperature of
//! macroasperity contacts of diameter d, with the heat q = tau v made in
//! them (tau = mu p / phi, the pressure concentrated on a share phi of the
//! nominal area), interpolating his stationary and moving-source limits
//! (Persson & Xu 2025, eq. 26):
//!
//! ```text
//!   dT = q d / kappa / sqrt(1 + 0.39 J_d + J_h^2),  J_d = v d / D,  J_h = v h / D
//! ```
//!
//! with D = kappa / (rho C_V) and h ~ 1 nm. phi is the macroasperity
//! contacts' share of the patch, 10 to 30 % (Persson 2010). The contacts'
//! stress needs no nominal pressure of its own: rubber's real contact area
//! grows in proportion to the load (A / A_0 ~ 2 p / (xi |E|), Persson & Xu),
//! so the stress in the contacts, and with it the flash temperature, does
//! not; `flash_pressure_exponent` beta takes the pressure as p_ref (p /
//! p_ref)^beta (0: the contacts' stress is that at p_ref everywhere; 1: it
//! follows the element's pressure). An element entering the patch starts
//! cold and reaches the hot friction over its first few tenths of a
//! millimetre of sliding:
//!
//! ```text
//!   mu = mu_hot + (mu_cold - mu_hot) exp(-s / s_0),   s_0 ~ 0.2 d
//! ```
//!
//! (Persson & Xu 2025, eq. 28; mu_cold has both terms at T). The hot
//! friction's flash temperature is the one an element reaches over a slide
//! of ~1 mm from cold (the slide Persson & Xu give for it to develop): where
//! its heat balance is stable that is the balance, and where heating raises
//! the friction enough for the balance to have more than one root (glassy
//! adhesion on the cold side, the APE-168 jump) it stays continuous.
//!
//! The flash temperature grows with the sliding speed (~ sqrt(v)), so at
//! the slide of a locked wheel (20 m/s) the adhesion runs far hotter, on
//! the rubbery side of its peak, than at the tire's peak force (2 to 3
//! m/s), and the hysteresis, at the surface temperature, a decade further
//! onto its glassy side: friction falls with sliding speed above the
//! peak, as Persson's hot branch does (2006: above ~1 cm/s; 2010: "for v >
//! 0.001 m/s the flash temperature result in a lowering of the sliding
//! friction"). The peak load sensitivity of friction comes from the
//! footprint and a (p / p_ref)^-n of the patch's mean pressure (of the
//! mean, not each element's: per element it would let the patch's
//! near-zero-pressure edges grip without bound).
//!
//! # Cost
//!
//! Evaluated once per step and cell, not per Newton iteration: the speed is
//! the cell base's slip speed at the start of the solve and the sliding
//! distance the one carried in, so the limits are fixed during the carcass
//! iteration. The hot friction's flash temperature is found once per step
//! at the patch's mean pressure; with beta > 0 each cell then scales it by
//! its own pressure (one curve evaluation per table node).

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use serde::Deserialize;

/// 0 degC in kelvin.
const ZERO_CELSIUS: f64 = 273.15;

/// 1 eV over Boltzmann's constant [K].
const KELVIN_PER_EV: f64 = 11_604.518;

/// Longest sliding history, in units of s_0, that still counts: beyond it
/// the element is hot (exp(-12) ~ 6e-6).
const COLD_MEMORY: f64 = 12.0;

/// Sliding speed at which [`FrictionLaw::temperature_grip`] compares
/// temperatures [m/s]: about the slide at the peak force (20 m/s at 6 deg).
const GRIP_SPEED: f64 = 2.0;

/// Steps of the patch's mean flash temperature from cold, and each step's
/// slide in units of s_0: 8 x 0.7 s_0 = 5.6 s_0, ~1.1 mm at s_0 = 0.2 mm,
/// about the slide Persson & Xu (2025) give for the flash temperature to
/// develop fully ("typically about 1 mm").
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

/// Friction law parameters, the optional `[brush.friction]` section of a
/// tire file. Without it the brush runs on constant `friction_x` /
/// `friction_y`; with it those become the law's scale per axis (the
/// anisotropy is their ratio).
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FrictionLaw {
    /// Glass transition temperature T_g [degC]: the compound's knob, it
    /// places the temperature window.
    pub glass_temperature_c: f64,
    /// WLF constant C [-].
    #[serde(default = "default_wlf_c")]
    pub wlf_c: f64,
    /// WLF constant T_1 [K].
    #[serde(default = "default_wlf_t1")]
    pub wlf_t1: f64,
    /// Activation energy E_a of the Arrhenius shift that takes over from the
    /// WLF far above T_g [eV] (module docs); 0 (default): WLF throughout.
    #[serde(default)]
    pub activation_energy_ev: f64,
    /// log10 of the reduced sliding speed (at T_g) [m/s] where adhesion peaks.
    pub adhesion_log_speed: f64,
    /// Persson's c in exp(-c [log10(v / v*)]^2) [-].
    #[serde(default = "default_adhesion_c")]
    pub adhesion_c: f64,
    /// log10 of the reduced sliding speed (at T_g) [m/s] where hysteresis
    /// friction peaks.
    pub hysteresis_log_speed: f64,
    /// Standard deviation of the hysteresis bell [decades of speed] (on the
    /// rubbery side; on both without `hysteresis_glassy_width`).
    pub hysteresis_width: f64,
    /// Standard deviation of the bell on the glassy side, above its peak
    /// speed [decades] (default: `hysteresis_width`, symmetric).
    #[serde(default)]
    pub hysteresis_glassy_width: Option<f64>,
    /// Hysteresis share of the friction at its peak [-] (adhesion the rest).
    pub hysteresis_share: f64,
    /// Hysteresis friction left on the glassy side, as a share of its peak
    /// [-]: the bell falls to this level above its peak speed instead of to
    /// zero (glassy rubber still grips). 0 (default): a symmetric bell.
    #[serde(default)]
    pub hysteresis_glassy_level: f64,
    /// Share phi of the nominal contact area carrying the pressure in
    /// macroasperity contacts, for the flash temperature [-] (0 < phi <= 1).
    pub flash_contact_fraction: f64,
    /// beta in the flash heating's p_ref (p / p_ref)^beta [-]: 1 (default)
    /// heats with the nominal pressure; 0 with a contact stress that does
    /// not change with it (module docs).
    #[serde(default = "default_flash_pressure_exponent")]
    pub flash_pressure_exponent: f64,
    /// Macroasperity contact diameter d [m].
    #[serde(default = "default_diameter")]
    pub macroasperity_diameter: f64,
    /// Sliding distance s_0 over which an element turns from cold to hot [m].
    #[serde(default = "default_flash_distance")]
    pub flash_distance: f64,
    /// Rubber density [kg/m^3].
    #[serde(default = "default_density")]
    pub density: f64,
    /// Rubber specific heat C_V [J/(kg K)].
    #[serde(default = "default_heat_capacity")]
    pub specific_heat: f64,
    /// Rubber thermal conductivity kappa [W/(m K)].
    #[serde(default = "default_conductivity")]
    pub conductivity: f64,
    /// Width of the contact patch [m], for its pressure.
    pub contact_width: f64,
    /// n in an explicit (p / p_ref)^-n of the patch's mean pressure [-]; 0
    /// (default) for none.
    #[serde(default)]
    pub pressure_sensitivity: f64,
    /// p_ref [kPa].
    #[serde(default = "default_reference_pressure")]
    pub reference_pressure_kpa: f64,
    /// Sliding speeds below this are taken at it [m/s] (the curve's low-speed
    /// end is static friction).
    #[serde(default = "default_min_speed")]
    pub min_sliding_speed: f64,
    /// Surface temperature at which the brush is fitted and tested, and which
    /// it uses with the thermal grip off [degC].
    pub reference_temperature_c: f64,
    /// Road speed of the steady-state curves and the fit [m/s].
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

    /// log10 a_T at `temperature` [K] (WLF, reference T_g; with an
    /// activation energy, Arrhenius above the crossover). Below
    /// T_g - T_1 / 2 it is held (no rubber runs there).
    pub fn log_shift(&self, temperature: f64) -> f64 {
        self.shift().at(temperature)
    }

    /// The shift factor with its constants worked out, for evaluating it
    /// many times.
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

    /// b = E_a / (k_B ln 10) [K]: the Arrhenius log10 a_T is b (1/T - 1/T_ref).
    fn arrhenius_slope(&self) -> f64 {
        self.activation_energy_ev * KELVIN_PER_EV / std::f64::consts::LN_10
    }

    /// T - T_g [K] where the Arrhenius shift takes over from the WLF: where
    /// their slopes in temperature match, C T_1 / (T_1 + d)^2 = b / (T_g +
    /// d)^2, so log10 a_T and its slope are continuous. None without an
    /// activation energy, or one so low the WLF is never the steeper.
    pub fn arrhenius_crossover(&self) -> Option<f64> {
        if self.activation_energy_ev <= 0.0 {
            return None;
        }
        let r = (self.wlf_c * self.wlf_t1 / self.arrhenius_slope()).sqrt();
        let d = (r * self.glass_temperature() - self.wlf_t1) / (1.0 - r);
        (r < 1.0 && d > 0.0).then_some(d)
    }

    /// Hysteresis friction at reduced log-speed x, relative to its peak [-]:
    /// a bell on the rubbery side, falling to the glassy level above its
    /// peak speed.
    pub fn hysteresis(&self, x: f64) -> f64 {
        let dx = x - self.hysteresis_log_speed;
        if dx > 0.0 {
            let h = dx / self.hysteresis_glassy_width.unwrap_or(self.hysteresis_width);
            self.hysteresis_glassy_level + (1.0 - self.hysteresis_glassy_level) * (-0.5 * h * h).exp()
        } else {
            let h = dx / self.hysteresis_width;
            (-0.5 * h * h).exp()
        }
    }

    /// Adhesive friction at reduced log-speed x, relative to its peak [-]
    /// (Persson's log-Gaussian).
    pub fn adhesion(&self, x: f64) -> f64 {
        let a = x - self.adhesion_log_speed;
        (-self.adhesion_c * a * a).exp()
    }

    /// The master curve at reduced log-speed x [-], at most 1: both terms at
    /// the same temperature (the cold curve).
    pub fn master(&self, x: f64) -> f64 {
        self.hysteresis_share * self.hysteresis(x) + (1.0 - self.hysteresis_share) * self.adhesion(x)
    }

    /// The friction [-] at log10 of the sliding speed `log_speed`, with the
    /// hysteresis at the tread surface's temperature `temperature` [K] and
    /// the adhesion at that plus the flash temperature `rise` [K].
    fn flashed(&self, shift: &Shift, log_speed: f64, temperature: f64, rise: f64) -> f64 {
        let w = self.hysteresis_share;
        w * self.hysteresis(log_speed + shift.at(temperature)) + (1.0 - w) * self.adhesion(log_speed + shift.at(temperature + rise))
    }

    /// The friction's change with surface temperature `temperature` [K],
    /// relative to the reference temperature [-]: the hot curve of an element
    /// sliding at 2 m/s at the reference pressure, with the flash temperature
    /// it has at the reference temperature (`mu_scale` the brush's mu). A
    /// cheap stand-in for the tire's peak force against temperature, for
    /// telemetry: the forces don't use it.
    pub fn temperature_grip(&self, temperature: f64, mu_scale: f64) -> f64 {
        let rise = self.flash_per_stress(GRIP_SPEED) * mu_scale * self.reference_pressure_kpa * 1e3 / self.flash_contact_fraction;
        let (x, shift) = (GRIP_SPEED.log10(), self.shift());
        self.flashed(&shift, x, temperature, rise) / self.flashed(&shift, x, self.reference_temperature(), rise)
    }

    /// The friction curve [-] (times the brush's mu scale) at sliding speed
    /// `speed` [m/s] and rubber temperature `temperature` [K].
    pub fn curve(&self, speed: f64, temperature: f64) -> f64 {
        self.master(speed.max(self.min_sliding_speed).log10() + self.log_shift(temperature))
    }

    /// Flash temperature per unit macroasperity shear stress [K/Pa] at
    /// sliding speed `speed` [m/s].
    pub fn flash_per_stress(&self, speed: f64) -> f64 {
        const H: f64 = 1e-9; // Persson's h, the heated layer at very high speed
        let v = speed.max(0.0);
        let d = self.macroasperity_diameter;
        let diffusivity = self.conductivity / (self.density * self.specific_heat);
        let (jd, jh) = (v * d / diffusivity, v * H / diffusivity);
        v * d / self.conductivity / (1.0 + 0.39 * jd + jh * jh).sqrt()
    }

    /// The nominal pressure whose friction heats the contacts [Pa]:
    /// p_ref (p / p_ref)^beta at contact pressure `pressure` [Pa].
    pub fn flash_pressure(&self, pressure: f64) -> f64 {
        let beta = self.flash_pressure_exponent;
        if beta == 1.0 {
            pressure
        } else if beta == 0.0 {
            self.reference_pressure_kpa * 1e3
        } else {
            let p_ref = self.reference_pressure_kpa * 1e3;
            p_ref * (pressure.max(0.0) / p_ref).powf(beta)
        }
    }

    /// The (p / p_ref)^-n factor at pressure `pressure` [Pa].
    pub fn pressure_factor(&self, pressure: f64) -> f64 {
        if self.pressure_sensitivity == 0.0 || pressure <= 0.0 {
            1.0
        } else {
            (pressure / (self.reference_pressure_kpa * 1e3)).powf(-self.pressure_sensitivity)
        }
    }

    /// Conditions of one step: sliding speed `speed` [m/s], surface
    /// temperature `temperature` [K], mean contact pressure `pressure` [Pa]
    /// and `mu_scale`, the brush's mu (times grip) that the curve scales.
    pub fn at(&self, speed: f64, temperature: f64, pressure: f64, mu_scale: f64) -> FrictionStep {
        let v = speed.max(self.min_sliding_speed);
        let log_speed = v.log10();
        let flash = self.flash_per_stress(v) * mu_scale / self.flash_contact_fraction;
        let shift = self.shift();
        let cold = self.master(log_speed + shift.at(temperature));
        // Hot friction at the mean pressure: the flash temperature an element
        // reaches over its first FLASH_STEPS * FLASH_RELAXATION s_0 of
        // sliding from cold, relaxing towards the balance of its friction
        // heat, d(dT)/ds = (K mu(dT) - dT) / s_0 with K = flash p pf and
        // mu(dT) the hysteresis at the surface temperature plus the adhesion
        // at T + dT (explicit steps of FLASH_RELAXATION s_0). Where the
        // balance is stable this is it; where heating raises the friction
        // enough to have more than one balance (glassy adhesion, cold side)
        // a finite slide stays continuous in the conditions, where the first
        // balance would jump.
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

/// log10 a_T of a [`FrictionLaw`] ([`FrictionLaw::shift`]).
#[derive(Debug, Clone, Copy)]
pub struct Shift {
    tg: f64,
    c: f64,
    t1: f64,
    /// T - T_g where the Arrhenius takes over [K] (infinite: never).
    crossover: f64,
    /// The Arrhenius branch's constant: log10 a_T = arrhenius + b / T.
    arrhenius: f64,
    b: f64,
}

impl Shift {
    /// log10 a_T at `temperature` [K].
    pub fn at(&self, temperature: f64) -> f64 {
        let d = (temperature - self.tg).max(-0.5 * self.t1);
        if d > self.crossover { self.arrhenius + self.b / (self.tg + d) } else { -self.c * d / (self.t1 + d) }
    }
}

/// One step's friction conditions, shared by the cells.
#[derive(Debug, Clone, Copy)]
pub struct FrictionStep {
    law: FrictionLaw,
    shift: Shift,
    log_speed: f64,
    temperature: f64,
    /// Cold curve (at the surface temperature) [-].
    cold: f64,
    /// Its hysteresis part, which flash heating leaves alone [-].
    hysteresis: f64,
    /// Flash temperature per pascal of contact pressure (times the pressure
    /// factor), with the patch's mean hot friction as the heat source [K/Pa].
    flash_rise: f64,
    mean_pressure: f64,
    /// (p / p_ref)^-n at the patch's mean pressure [-].
    pressure_factor: f64,
}

impl FrictionStep {
    /// The friction curve [-] of an element at contact pressure `pressure`
    /// [Pa] that has slid `slid` [m] since it entered the patch.
    pub fn cell(&self, pressure: f64, slid: f64) -> f64 {
        if slid <= 0.0 { self.cold_cell() } else { self.blend(self.hot_at(pressure), slid) }
    }

    /// Hot curve of an element at contact pressure `pressure` [Pa], with
    /// the pressure factor [-].
    pub fn hot_at(&self, pressure: f64) -> f64 {
        let law = &self.law;
        let pf = self.pressure_factor;
        let rise = self.flash_rise * law.flash_pressure(pressure) * pf;
        pf * (self.hysteresis + (1.0 - law.hysteresis_share) * law.adhesion(self.log_speed + self.shift.at(self.temperature + rise)))
    }

    /// The friction curve of an element whose hot curve is `hot` [-] and
    /// that has slid `slid` [m]: cold at first, hot after a few s_0.
    pub fn blend(&self, hot: f64, slid: f64) -> f64 {
        let memory = slid / self.law.flash_distance;
        if memory <= 0.0 {
            self.cold_cell()
        } else if memory >= COLD_MEMORY {
            hot
        } else {
            hot + (self.cold_cell() - hot) * (-memory).exp()
        }
    }

    /// [`Self::hot_at`] tabulated over contact pressures 0 ..= `top` [Pa],
    /// for the cells to interpolate: the curve is smooth in pressure, and a
    /// few evaluations serve the whole patch.
    pub fn hot_table(&self, top: f64) -> HotTable {
        let step = top.max(1.0) / (HOT_NODES - 1) as f64;
        let mut values = [0.0; HOT_NODES];
        if self.law.flash_pressure_exponent == 0.0 {
            // The same at every pressure.
            values = [self.hot_at(self.mean_pressure); HOT_NODES];
        } else {
            for (i, v) in values.iter_mut().enumerate() {
                *v = self.hot_at(step * i as f64);
            }
        }
        HotTable { step, values }
    }

    /// Cold curve at the step's speed and surface temperature [-].
    pub fn cold(&self) -> f64 {
        self.cold
    }

    /// Cold curve of an element, with the pressure factor [-].
    pub fn cold_cell(&self) -> f64 {
        self.cold * self.pressure_factor
    }

    /// Hot curve at the patch's mean pressure [-].
    pub fn hot(&self) -> f64 {
        self.cell(self.mean_pressure, f64::INFINITY)
    }

    /// Flash temperature at the patch's mean pressure [K].
    pub fn mean_flash_temperature(&self) -> f64 {
        self.flash_rise * self.law.flash_pressure(self.mean_pressure) * self.pressure_factor
    }
}

/// Pressures the hot curve is tabulated at, per step.
const HOT_NODES: usize = 7;

/// The hot curve against contact pressure, for one step
/// ([`FrictionStep::hot_table`]).
#[derive(Debug, Clone, Copy)]
pub struct HotTable {
    step: f64,
    values: [f64; HOT_NODES],
}

impl HotTable {
    /// The hot curve at contact pressure `pressure` [Pa] (linear between the
    /// nodes, held past the top).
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

    /// A law like the FF1600's, for tests.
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

    /// WLF: no shift at T_g, ~ -C at very high temperature, and more decades
    /// per kelvin close to T_g than far above it.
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

    /// With 1 eV the Arrhenius shift takes over ~96 K above T_g (the WLF's
    /// range, Ferry: up to ~T_g + 100 K), with the shift and its slope
    /// continuous there, the WLF below and E_a / (k T^2 ln 10) per kelvin
    /// above; it is steeper than the WLF far above T_g.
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

    /// Persson & Xu: ~40 degC at 1 m/s with these rubber constants for a
    /// shear stress of a few hundred kPa; the stationary limit q d / kappa
    /// at low speed.
    #[test]
    fn flash_temperature() {
        let l = law();
        let k = l.flash_per_stress(1.0);
        let tau = 40.0 / k;
        assert!((0.4e6..0.9e6).contains(&tau), "{tau} Pa for 40 K at 1 m/s");
        let slow = 1e-8;
        assert!((l.flash_per_stress(slow) / (slow * 1e-3 / 0.3) - 1.0).abs() < 1e-3);
        // Moving source: ~ sqrt(v).
        let r = l.flash_per_stress(16.0) / l.flash_per_stress(1.0);
        assert!((r - 4.0).abs() < 0.1, "{r}");
    }

    /// The hot friction solves its own flash temperature.
    #[test]
    fn hot_friction_is_self_consistent() {
        let l = FrictionLaw { pressure_sensitivity: 0.0, flash_pressure_exponent: 1.0, ..law() };
        let (v, t, p, scale) = (2.0, 65.0 + ZERO_CELSIUS, 1.2e5, 1.5);
        let s = l.at(v, t, p, scale);
        let hot = s.hot();
        let rise = l.flash_per_stress(v) * scale * hot * p / l.flash_contact_fraction;
        assert!((s.mean_flash_temperature() - rise).abs() < 1e-3 * rise, "{} vs {rise}", s.mean_flash_temperature());
        // The hysteresis at the surface temperature, the adhesion at the flash.
        let x = |t: f64| v.log10() + l.log_shift(t);
        let w = l.hysteresis_share;
        assert!((hot - (w * l.hysteresis(x(t)) + (1.0 - w) * l.adhesion(x(t + rise)))).abs() < 1e-5);
        assert!((s.cold() - l.curve(v, t)).abs() < 1e-12);
        assert!(rise > 30.0, "{rise} K");
        // History: cold at the start of sliding, hot after ~1 mm.
        assert_eq!(s.cell(p, 0.0), s.cold());
        assert!((s.cell(p, 5e-3) - hot).abs() < 1e-9);
        let e = s.cell(p, l.flash_distance);
        assert!((e - (hot + (s.cold() - hot) / std::f64::consts::E)).abs() < 1e-12);
        // The table the cells use, up to the top pressure of a patch like the
        // FF1600 front's: exact at its nodes, within 1 % between (the adhesion
        // turns fastest at the lowest pressures, the patch's lightest edges).
        let table = s.hot_table(1.5e5);
        for i in 0..=150 {
            let q = 1e3 * i as f64;
            let tol = if i % 25 == 0 { 1e-12 } else { 1e-2 };
            assert!((table.at(q) / s.hot_at(q) - 1.0).abs() < tol, "{q} Pa: {} vs {}", table.at(q), s.hot_at(q));
        }
        // With beta 0 the contacts heat at the reference pressure's stress,
        // whatever the element's pressure.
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
        assert!((l.pressure_factor(2e5) - (2e5 / 1.05e5f64).powf(-0.1)).abs() < 1e-12);
        assert!(l.validate().is_ok());
        assert!(FrictionLaw { flash_contact_fraction: 0.0, ..l }.validate().is_err());
        assert!(FrictionLaw { hysteresis_share: 1.5, ..l }.validate().is_err());
    }
}
