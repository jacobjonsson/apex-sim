#![deny(clippy::disallowed_types)]

use apex_core::fmath::PortableMath;
use crate::brakes::{by_temperature, interpolate, relax};
use serde::Deserialize;
use std::f64::consts::PI;

const RPM_TO_RAD_S: f64 = 2.0 * PI / 60.0;

pub const NEUTRAL: i32 = 0;
pub const REVERSE: i32 = -1;

const SEQUENTIAL_LOCKOUT_SPEED: f64 = 5.0;

const DOG_MATCH_RPM: f64 = 300.0;

const DOG_FREE_ENGAGEMENT: f64 = 0.05;

const DRAG_SMOOTHING: f64 = 1.0;

const STUCK_SLIP: f64 = 1e-3;

const ZERO_CELSIUS: f64 = 273.15;

const CAPACITY_ITERATIONS: usize = 12;

const CYCLE: f64 = 4.0 * PI;

const ATMOSPHERE: f64 = 101_325.0;

const POLYTROPIC: f64 = 1.3;

const LEAK_TIME: f64 = 0.5;

const MAX_CYLINDERS: usize = 16;

#[derive(Debug, Clone, Copy, PartialEq)]
struct Charge {
    a: f64,
    b: f64,
}

impl Charge {
    const FULL: Self = Self { a: 1.0, b: 1.0 };

    fn scaled(self, k: f64) -> Self {
        Self { a: k * self.a, b: k * self.b }
    }
}

type Charges = [Charge; MAX_CYLINDERS];

const BURN_ANGLE: f64 = 45.0 * PI / 180.0;

const WIEBE_A: f64 = 5.0;
const WIEBE_M: i32 = 2;

const GAUSS_8: [(f64, f64); 4] = [
    (0.183_434_642_495_649_8, 0.362_683_783_378_362),
    (0.525_532_409_916_329, 0.313_706_645_877_887_3),
    (0.796_666_477_413_626_7, 0.222_381_034_453_374_5),
    (0.960_289_856_497_536_3, 0.101_228_536_290_376_3),
];

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EngineParams {
    pub inertia: f64,
    pub idle_rpm: f64,
    pub rev_limit_rpm: f64,
    pub torque_curve: Vec<[f64; 2]>,
    pub friction: [f64; 2],
    pub starter: StarterParams,
    #[serde(default)]
    pub compression: Option<CompressionParams>,
    #[serde(default)]
    pub oil: OilParams,
    #[serde(default)]
    pub turbo: Option<TurboParams>,
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TurboParams {
    pub na_share: f64,
    pub threshold_rpm: f64,
    pub full_boost_rpm: f64,
    pub spool_time: f64,
    pub decay_time: f64,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TurboState {
    pub boost: f64,
    pub wastegate: f64,
}

const MIN_EXHAUST_FLOW: f64 = 0.05;

impl TurboParams {
    pub fn torque_share(&self, boost: f64) -> f64 {
        self.na_share + (1.0 - self.na_share) * boost
    }

    pub fn exhaust_flow(&self, rpm: f64, throttle: f64, boost: f64) -> f64 {
        (rpm / self.full_boost_rpm).max(0.0) * throttle.clamp(0.0, 1.0) * self.torque_share(boost)
    }

    fn threshold_flow(&self) -> f64 {
        self.na_share * self.threshold_rpm / self.full_boost_rpm
    }

    pub fn step(&self, state: &mut TurboState, rpm: f64, throttle: f64, dt: f64) {
        let flow = self.exhaust_flow(rpm, throttle, state.boost);
        let e0 = self.threshold_flow();
        let target = ((flow - e0) / (1.0 - e0)).clamp(0.0, 1.0);
        state.wastegate = if flow > 1.0 { 1.0 - 1.0 / flow } else { 0.0 };
        let tau = if target > state.boost { self.spool_time / flow.max(MIN_EXHAUST_FLOW) } else { self.decay_time };
        state.boost += (target - state.boost) * -(-dt / tau).pexp_m1();
    }

    fn validate(&self) -> bool {
        (0.0..1.0).contains(&self.na_share)
            && self.na_share > 0.0
            && self.threshold_rpm > 0.0
            && self.full_boost_rpm > self.threshold_rpm
            && self.spool_time > 0.0
            && self.decay_time > 0.0
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct OilParams {
    pub warm: f64,
    pub viscosity: [f64; 2],
    pub friction_exponent: f64,
    pub heat_capacity: f64,
    pub heat_share: f64,
    pub cooling: f64,
    pub fast_idle: f64,
}

impl Default for OilParams {
    fn default() -> Self {
        Self {
            warm: ZERO_CELSIUS + 90.0,
            viscosity: [95.0, 14.0],
            friction_exponent: 0.25,
            heat_capacity: 60e3,
            heat_share: 1.0,
            cooling: 8.0,
            fast_idle: 0.005,
        }
    }
}

impl OilParams {
    pub fn viscosity(&self, temperature: f64) -> f64 {
        let [v40, v100] = self.viscosity;
        let c = 95.0;
        let b = (v40 / v100).pln() / (1.0 / (40.0 + c) - 1.0 / (100.0 + c));
        v100 * (b * (1.0 / (temperature - ZERO_CELSIUS + c) - 1.0 / (100.0 + c))).pexp()
    }

    pub fn friction_factor(&self, temperature: f64) -> f64 {
        if temperature >= self.warm {
            return 1.0;
        }
        (self.viscosity(temperature) / self.viscosity(self.warm)).ppowf(self.friction_exponent)
    }

    pub fn idle_factor(&self, temperature: f64) -> f64 {
        if temperature >= self.warm {
            return 1.0;
        }
        1.0 + (self.fast_idle * (self.warm - temperature)).min(0.6)
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CompressionParams {
    pub cylinders: u32,
    pub displacement: f64,
    pub ratio: f64,
    pub loss: f64,
    #[serde(default = "pulses_on")]
    pub firing_pulses: bool,
    #[serde(default = "unboosted")]
    pub intake_pressure: f64,
    #[serde(default = "best_timing")]
    pub spark_advance: f64,
}

fn pulses_on() -> bool {
    true
}

fn unboosted() -> f64 {
    1.0
}

fn best_timing() -> f64 {
    15.0
}

impl CompressionParams {
    fn burn_start(&self) -> f64 {
        -self.spark_advance.to_radians()
    }

    fn volumes(&self) -> (f64, f64) {
        let swept = self.displacement / f64::from(self.cylinders);
        (swept, swept / (self.ratio - 1.0))
    }

    fn cylinder_work(&self, phi: f64) -> f64 {
        self.cylinder_work_losing(phi, self.loss)
    }

    fn cylinder_work_losing(&self, phi: f64, loss: f64) -> f64 {
        let (_, clearance) = self.volumes();
        let bdc = self.volume(PI);
        let (full, lost) = (Charge::FULL, Charge::FULL.scaled(1.0 - loss));
        let tdc = self.closed_work(full, bdc, clearance);
        match phi {
            p if p < -PI => 0.0,
            p if p < 0.0 => self.closed_work(full, bdc, self.volume(p)),
            p if p < PI => tdc + self.closed_work(lost, clearance, self.volume(p)),
            _ => loss * tdc,
        }
    }

    fn compressed(&self, v: f64) -> f64 {
        (self.volume(PI) / v).ppowf(POLYTROPIC)
    }

    fn closed_work(&self, charge: Charge, from: f64, to: f64) -> f64 {
        let bdc = self.volume(PI);
        let n = POLYTROPIC;
        ATMOSPHERE * (charge.a * bdc.ppowf(n) * (to.ppowf(1.0 - n) - from.ppowf(1.0 - n)) / (1.0 - n) - charge.b * (to - from))
    }

    fn phase(&self, i: usize, angle: f64) -> f64 {
        (angle - i as f64 * CYCLE / f64::from(self.cylinders) + 0.5 * CYCLE).rem_euclid(CYCLE) - 0.5 * CYCLE
    }

    fn fresh_charges(&self, angle: f64) -> Charges {
        let mut charges = [Charge::FULL; MAX_CYLINDERS];
        for (i, c) in charges.iter_mut().enumerate().take(self.cylinders as usize) {
            if (0.0..PI).contains(&self.phase(i, angle)) {
                *c = Charge::FULL.scaled(1.0 - self.loss);
            }
        }
        charges
    }

    fn leaked_charges(&self, angle: f64) -> Charges {
        let mut charges = [Charge::FULL; MAX_CYLINDERS];
        for (i, c) in charges.iter_mut().enumerate().take(self.cylinders as usize) {
            let phi = self.phase(i, angle);
            if phi.abs() < PI {
                c.a = 1.0 / self.compressed(self.volume(phi));
            }
        }
        charges
    }

    fn sweep_charges(&self, angle: f64, sweep: f64, charges: &mut Charges) -> f64 {
        let forward = sweep >= 0.0;
        let mut work = 0.0;
        for (i, charge) in charges.iter_mut().enumerate().take(self.cylinders as usize) {
            let mut phi = self.phase(i, angle);
            let end = phi + sweep;
            let mut c = *charge;
            let mut k = if forward { (phi / PI).floor() } else { (phi / PI).ceil() - 1.0 } as i64;
            loop {
                let far = if forward { (k + 1) as f64 * PI } else { k as f64 * PI };
                let to = if forward { far.min(end) } else { far.max(end) };
                if matches!(k.rem_euclid(4), 0 | 3) {
                    work += self.closed_work(c, self.volume(phi), self.volume(to));
                }
                if to != far {
                    break;
                }
                match (if forward { k + 1 } else { k }).rem_euclid(4) {
                    0 => c = c.scaled(1.0 - self.loss),
                    1 | 3 => c = Charge::FULL,
                    _ => {}
                }
                k += if forward { 1 } else { -1 };
                phi = to;
            }
            *charge = c;
        }
        work
    }

    fn leak(&self, angle: f64, dt: f64, charges: &mut Charges) {
        let keep = (-dt / LEAK_TIME).pexp();
        for (i, c) in charges.iter_mut().enumerate().take(self.cylinders as usize) {
            let phi = self.phase(i, angle);
            if phi.abs() < PI {
                let air = c.b / self.compressed(self.volume(phi));
                c.a = air + (c.a - air) * keep;
            }
        }
    }

    fn gas_torque(&self, angle: f64, sweep: f64, charges: &Charges) -> f64 {
        if sweep.abs() < 1e-9 {
            let (swept, _) = self.volumes();
            return (0..self.cylinders as usize)
                .map(|i| {
                    let phi = self.phase(i, angle);
                    if phi.abs() >= PI {
                        return 0.0;
                    }
                    let c = charges[i];
                    ATMOSPHERE * (c.a * self.compressed(self.volume(phi)) - c.b) * 0.5 * swept * phi.psin()
                })
                .sum();
        }
        let mut after = *charges;
        self.sweep_charges(angle, sweep, &mut after) / sweep
    }

    fn volume(&self, phi: f64) -> f64 {
        let (swept, clearance) = self.volumes();
        clearance + 0.5 * swept * (1.0 - phi.pcos())
    }

    fn burnt(&self, phi: f64) -> f64 {
        let s = ((phi - self.burn_start()) / BURN_ANGLE).clamp(0.0, 1.0);
        (1.0 - (-WIEBE_A * s.powi(WIEBE_M + 1)).pexp()) / (1.0 - (-WIEBE_A).pexp())
    }

    fn burn_rate(&self, phi: f64) -> f64 {
        let s = (phi - self.burn_start()) / BURN_ANGLE;
        if !(0.0..=1.0).contains(&s) {
            return 0.0;
        }
        WIEBE_A * f64::from(WIEBE_M + 1) * s.powi(WIEBE_M) * (-WIEBE_A * s.powi(WIEBE_M + 1)).pexp() / BURN_ANGLE / (1.0 - (-WIEBE_A).pexp())
    }

    fn burn_integral(&self, phi: f64) -> f64 {
        let start = self.burn_start();
        let end = phi.min(start + BURN_ANGLE);
        if end <= start {
            return 0.0;
        }
        let half = 0.5 * (end - start);
        let f = |theta: f64| self.burn_rate(theta) * self.volume(theta).ppowf(POLYTROPIC - 1.0);
        [start, start + half]
            .iter()
            .map(|&from| {
                let (mid, r) = (from + 0.5 * half, 0.5 * half);
                GAUSS_8.iter().map(|&(x, w)| w * (f(mid - r * x) + f(mid + r * x))).sum::<f64>() * r
            })
            .sum()
    }

    fn whole_burn_integral(&self) -> f64 {
        self.burn_integral(self.burn_start() + BURN_ANGLE)
    }

    fn burn_work(&self, phi: f64) -> f64 {
        self.burn_work_given(phi, self.whole_burn_integral())
    }

    fn burn_work_given(&self, phi: f64, whole_burn_integral: f64) -> f64 {
        if phi <= self.burn_start() {
            return 0.0;
        }
        let phi = phi.min(PI);
        let integral = if phi >= self.burn_start() + BURN_ANGLE { whole_burn_integral } else { self.burn_integral(phi) };
        (self.burnt(phi) - integral * self.volume(phi).ppowf(1.0 - POLYTROPIC)) / (POLYTROPIC - 1.0)
    }

    fn heat_for(&self, indicated: f64) -> f64 {
        self.heat_given(indicated, self.burn_work(PI))
    }

    fn heat_given(&self, indicated: f64, full_burn_work: f64) -> f64 {
        indicated * CYCLE / f64::from(self.cylinders) / full_burn_work
    }

    fn unwrapped(&self, angle: f64, per_cycle: f64, cylinder: impl Fn(f64) -> f64) -> f64 {
        let n = f64::from(self.cylinders);
        (0..self.cylinders)
            .map(|i| {
                let phi = angle - f64::from(i) * CYCLE / n + 0.5 * CYCLE;
                let cycles = (phi / CYCLE).floor();
                cycles * per_cycle + cylinder(phi - cycles * CYCLE - 0.5 * CYCLE)
            })
            .sum()
    }

    pub fn firing_ripple(&self, angle: f64, sweep: f64, indicated: f64, intake: f64) -> f64 {
        if sweep.abs() < 1e-9 {
            return 0.0;
        }
        let whole = self.whole_burn_integral();
        let full = self.burn_work_given(PI, whole);
        let heat = self.heat_given(indicated, full);
        let work = |a: f64| {
            let motoring = self.unwrapped(a, 0.0, |phi| self.cylinder_work_losing(phi, 0.0)) * intake / ATMOSPHERE;
            motoring + heat * self.unwrapped(a, full, |phi| self.burn_work_given(phi, whole))
        };
        (work(angle + sweep) - work(angle)) / sweep - indicated
    }

    pub fn cylinder_pressure(&self, phi: f64, indicated: f64, intake: f64) -> f64 {
        let (swept, clearance) = self.volumes();
        let v = self.volume(phi);
        let motoring = intake * ((swept + clearance) / v).ppowf(POLYTROPIC);
        motoring + self.heat_for(indicated) * self.burn_integral(phi) / v.ppowf(POLYTROPIC)
    }

    pub fn firing_pressure(&self, indicated: f64, intake: f64) -> (f64, f64) {
        let step = 0.25 * PI / 180.0;
        (0..=((BURN_ANGLE + 20.0 * PI / 180.0) / step) as usize)
            .map(|k| self.burn_start() + k as f64 * step)
            .map(|phi| (self.cylinder_pressure(phi, indicated, intake), phi))
            .fold((0.0, 0.0), |best, p| if p.0 > best.0 { p } else { best })
    }

    pub fn intake(&self, throttle: f64, share: f64) -> f64 {
        let full = ATMOSPHERE + (self.intake_pressure * 1e5 - ATMOSPHERE).max(0.0) * share.clamp(0.0, 1.0);
        let closed = 0.25 * ATMOSPHERE;
        closed + throttle.clamp(0.0, 1.0) * (full - closed)
    }

    pub fn cycle_work(&self) -> f64 {
        self.cylinder_work(PI)
    }

    #[cfg(test)]
    fn work(&self, angle: f64) -> f64 {
        self.unwrapped(angle, self.cycle_work(), |phi| self.cylinder_work(phi))
    }

    pub fn torque(&self, angle: f64) -> f64 {
        self.gas_torque(angle, 0.0, &self.fresh_charges(angle))
    }

    pub fn peak_pressure(&self) -> f64 {
        ATMOSPHERE * self.ratio.ppowf(POLYTROPIC)
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StarterParams {
    pub torque: f64,
    pub free_rpm: f64,
    pub fire_rpm: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ClutchParams {
    pub max_torque: f64,
    pub auto_engage_rpm: [f64; 2],
    #[serde(default = "default_pedal_travel")]
    pub pedal_travel: [f64; 2],
    #[serde(default)]
    pub thermal: Option<ClutchThermalParams>,
    #[serde(default)]
    pub friction: Option<ClutchFrictionParams>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ClutchFrictionParams {
    pub static_ratio: f64,
    pub sliding_by_slip_rpm: Vec<[f64; 2]>,
}

impl ClutchFrictionParams {
    pub fn sliding(&self, slip_rpm: f64) -> f64 {
        interpolate(&self.sliding_by_slip_rpm, slip_rpm.abs())
    }

    fn validate(&self) -> Result<(), &'static str> {
        let pts = &self.sliding_by_slip_rpm;
        let checks = [
            (self.static_ratio > 0.0 && self.static_ratio < 3.0, "clutch.friction.static_ratio must be in (0, 3)"),
            (!pts.is_empty(), "clutch.friction.sliding_by_slip_rpm needs at least one [rpm, ratio] point"),
            (pts.windows(2).all(|w| w[1][0] > w[0][0]) && pts[0][0] >= 0.0, "clutch.friction.sliding_by_slip_rpm: slip speeds must be >= 0 and increase"),
            (pts.iter().all(|q| q[1] > 0.0 && q[1] < 3.0), "clutch.friction.sliding_by_slip_rpm: ratios must be in (0, 3)"),
        ];
        checks.iter().find(|(ok, _)| !ok).map_or(Ok(()), |(_, msg)| Err(*msg))
    }
}

impl ClutchParams {
    pub fn fade(&self, temperature: f64) -> f64 {
        self.thermal.as_ref().map_or(1.0, |t| t.fade(temperature))
    }

    pub fn capacity(&self, temperature: f64, lining: Option<f64>) -> f64 {
        let clamp = self.thermal.as_ref().zip(lining).map_or(1.0, |(t, left)| t.clamp(left));
        self.max_torque * self.fade(temperature) * clamp
    }

    pub fn new_lining(&self) -> Option<f64> {
        self.thermal.as_ref().and_then(ClutchThermalParams::lining)
    }

    pub fn friction_ratio(&self, stuck: bool, slip_rpm: f64) -> f64 {
        match &self.friction {
            None => 1.0,
            Some(f) if stuck => f.static_ratio,
            Some(f) => f.sliding(slip_rpm),
        }
    }

    fn validate(&self) -> Result<(), &'static str> {
        if let Some(f) = &self.friction {
            f.validate()?;
        }
        let Some(t) = &self.thermal else {
            return Ok(());
        };
        let mu = &t.mu_by_temperature_c;
        let checks = [
            (t.heat_capacity > 0.0, "clutch.thermal.heat_capacity must be > 0"),
            (t.cooling.iter().all(|&c| c >= 0.0), "clutch.thermal.cooling must be >= 0"),
            (!mu.is_empty(), "clutch.thermal.mu_by_temperature_c needs at least one [degC, mu] point"),
            (mu.windows(2).all(|w| w[1][0] > w[0][0]), "clutch.thermal.mu_by_temperature_c: temperatures must increase"),
            (mu.iter().all(|q| q[1] > 0.0 && q[1] < 2.0), "clutch.thermal.mu_by_temperature_c: mu must be in (0, 2)"),
        ];
        checks.iter().find(|(ok, _)| !ok).map_or(Ok(()), |(_, msg)| Err(*msg))?;
        t.validate_wear()
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ClutchThermalParams {
    pub heat_capacity: f64,
    pub cooling: [f64; 2],
    pub mu_by_temperature_c: Vec<[f64; 2]>,
    #[serde(default)]
    pub lining_mm: Option<f64>,
    #[serde(default)]
    pub wear_mm_per_mj_by_temperature_c: Option<Vec<[f64; 2]>>,
    #[serde(default)]
    pub clamp_by_wear_mm: Option<Vec<[f64; 2]>>,
}

impl ClutchThermalParams {
    pub fn wears(&self) -> bool {
        self.lining_mm.is_some() && self.wear_mm_per_mj_by_temperature_c.is_some()
    }

    pub fn lining(&self) -> Option<f64> {
        self.wears().then(|| self.lining_mm.unwrap_or(0.0) * 1e-3)
    }

    pub fn wear_rate(&self, temperature: f64) -> f64 {
        self.wear_mm_per_mj_by_temperature_c.as_deref().map_or(0.0, |w| by_temperature(w, temperature) * 1e-9)
    }

    pub fn clamp(&self, lining_left: f64) -> f64 {
        let worn_mm = (self.lining_mm.unwrap_or(0.0) - lining_left * 1e3).max(0.0);
        self.clamp_by_wear_mm.as_deref().map_or(1.0, |c| interpolate(c, worn_mm))
    }

    fn validate_wear(&self) -> Result<(), &'static str> {
        let (Some(lining), Some(wear)) = (self.lining_mm, &self.wear_mm_per_mj_by_temperature_c) else {
            return match (self.lining_mm.is_some(), self.wear_mm_per_mj_by_temperature_c.is_some(), self.clamp_by_wear_mm.is_some()) {
                (false, false, false) => Ok(()),
                (false, false, true) => Err("clutch.thermal.clamp_by_wear_mm needs lining_mm and wear_mm_per_mj_by_temperature_c"),
                _ => Err("give clutch.thermal.lining_mm and wear_mm_per_mj_by_temperature_c together"),
            };
        };
        let clamp = self.clamp_by_wear_mm.as_deref().unwrap_or(&[[0.0, 1.0]]);
        let checks = [
            (lining > 0.0 && lining < 20.0, "clutch.thermal.lining_mm must be in (0, 20)"),
            (!wear.is_empty(), "clutch.thermal.wear_mm_per_mj_by_temperature_c needs at least one [degC, mm/MJ] point"),
            (wear.windows(2).all(|w| w[1][0] > w[0][0]), "clutch.thermal.wear_mm_per_mj_by_temperature_c: temperatures must increase"),
            (wear.iter().all(|q| q[1] >= 0.0), "clutch.thermal.wear_mm_per_mj_by_temperature_c: wear must be >= 0"),
            (!clamp.is_empty(), "clutch.thermal.clamp_by_wear_mm needs at least one [mm, ratio] point"),
            (clamp.windows(2).all(|w| w[1][0] > w[0][0]) && clamp[0][0] >= 0.0, "clutch.thermal.clamp_by_wear_mm: wear must be >= 0 and increase"),
            (clamp.iter().all(|q| q[1] > 0.0 && q[1] < 2.0), "clutch.thermal.clamp_by_wear_mm: ratios must be in (0, 2)"),
        ];
        checks.iter().find(|(ok, _)| !ok).map_or(Ok(()), |(_, msg)| Err(*msg))
    }

    pub fn nominal_mu(&self) -> f64 {
        self.mu_by_temperature_c.iter().map(|q| q[1]).fold(0.0, f64::max)
    }

    pub fn mu(&self, temperature: f64) -> f64 {
        by_temperature(&self.mu_by_temperature_c, temperature)
    }

    pub fn fade(&self, temperature: f64) -> f64 {
        self.mu(temperature) / self.nominal_mu()
    }

    pub fn cooling(&self, engine_omega: f64) -> f64 {
        let [still, spun] = self.cooling;
        still + spun * engine_omega.abs().ppowf(0.8)
    }
}

fn one() -> f64 {
    1.0
}

fn default_pedal_travel() -> [f64; 2] {
    [0.3, 0.7]
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GearboxParams {
    pub ratios: Vec<f64>,
    pub reverse_ratio: f64,
    pub final_drive: f64,
    pub shift_time: f64,
    pub engage_time: f64,
    pub input_inertia: f64,
    pub input_drag: [f64; 2],
    #[serde(default)]
    pub dog_bounce_energy: Option<f64>,
    #[serde(default)]
    pub barrel: Option<BarrelParams>,
    #[serde(default)]
    pub shift: ShiftMode,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum ShiftMode {
    Sequential,
    HPattern,
    #[default]
    Either,
}

impl ShiftMode {
    pub fn takes_shifter(self) -> bool {
        self != Self::Sequential
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BarrelParams {
    pub ratchet_energy: f64,
    #[serde(default = "default_blip_wait")]
    pub blip_wait: f64,
}

fn default_blip_wait() -> f64 {
    0.1
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum DriveLayout {
    #[default]
    Rear,
    Front,
    All,
}

impl DriveLayout {
    pub fn driven(self) -> [bool; 4] {
        [0, 1, 2, 3].map(|i| self.drives(i / 2))
    }

    pub fn corners(self) -> &'static [usize] {
        match self {
            Self::Rear => &[2, 3],
            Self::Front => &[0, 1],
            Self::All => &[0, 1, 2, 3],
        }
    }

    pub fn drives(self, axle: usize) -> bool {
        match self {
            Self::Rear => axle == 1,
            Self::Front => axle == 0,
            Self::All => true,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Rear => "rear",
            Self::Front => "front",
            Self::All => "all",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(untagged)]
pub enum PerShaft {
    Both(f64),
    Each([f64; 2]),
}

impl PerShaft {
    pub fn total(self) -> f64 {
        match self {
            Self::Both(v) => v,
            Self::Each([l, r]) => l + r,
        }
    }

    fn each(self, share: [f64; 2]) -> [f64; 2] {
        match self {
            Self::Both(v) => share.map(|s| s * v),
            Self::Each(e) => e,
        }
    }

    fn all(self, ok: impl Fn(f64) -> bool) -> bool {
        match self {
            Self::Both(v) => ok(v),
            Self::Each(e) => e.into_iter().all(ok),
        }
    }
}

fn shaft_share(lengths: Option<[f64; 2]>, diameters: Option<[f64; 2]>) -> [f64; 2] {
    let Some(l) = lengths else {
        return [0.5; 2];
    };
    let d = diameters.unwrap_or([1.0; 2]);
    let w = [d[0].powi(4) / l[0], d[1].powi(4) / l[1]];
    [w[0] / (w[0] + w[1]), w[1] / (w[0] + w[1])]
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DrivelineParams {
    #[serde(default)]
    pub layout: DriveLayout,
    pub inertia: f64,
    pub stiffness: PerShaft,
    pub damping: PerShaft,
    #[serde(default)]
    pub shaft_lengths: Option<[f64; 2]>,
    #[serde(default)]
    pub shaft_diameters: Option<[f64; 2]>,
    #[serde(default)]
    pub spider_inertia: f64,
    pub efficiency: f64,
    pub drag: [f64; 2],
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LsdParams {
    pub preload: f64,
    pub power_ramp: f64,
    pub coast_ramp: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CentreDiffParams {
    pub front_share: f64,
    #[serde(default)]
    pub preload: f64,
    #[serde(default)]
    pub power_ramp: f64,
    #[serde(default)]
    pub coast_ramp: f64,
    #[serde(default)]
    pub viscous: f64,
    #[serde(default)]
    pub locked: bool,
    #[serde(default = "one")]
    pub front_ratio: f64,
    #[serde(default)]
    pub front_stiffness: Option<PerShaft>,
    #[serde(default)]
    pub front_damping: Option<PerShaft>,
    #[serde(default)]
    pub front_shaft_lengths: Option<[f64; 2]>,
    #[serde(default)]
    pub front_shaft_diameters: Option<[f64; 2]>,
    #[serde(default)]
    pub front_spider_inertia: f64,
}

impl CentreDiffParams {
    pub fn open(front_share: f64) -> Self {
        Self {
            front_share,
            preload: 0.0,
            power_ramp: 0.0,
            coast_ramp: 0.0,
            viscous: 0.0,
            locked: false,
            front_ratio: 1.0,
            front_stiffness: None,
            front_damping: None,
            front_shaft_lengths: None,
            front_shaft_diameters: None,
            front_spider_inertia: 0.0,
        }
    }

    fn has_clutch(&self) -> bool {
        self.locked || self.preload > 0.0 || self.power_ramp > 0.0 || self.coast_ramp > 0.0
    }

    fn capacity(&self, tin: f64) -> f64 {
        if self.locked {
            return f64::INFINITY;
        }
        let ramp = if tin >= 0.0 { self.power_ramp } else { self.coast_ramp };
        self.preload + ramp * tin.abs()
    }
}

#[derive(Debug, Clone, Deserialize)]
pub struct DrivetrainParams {
    pub engine: EngineParams,
    pub clutch: ClutchParams,
    pub gearbox: GearboxParams,
    pub driveline: DrivelineParams,
    pub lsd: Option<LsdParams>,
    #[serde(default)]
    pub front_lsd: Option<LsdParams>,
    #[serde(default)]
    pub centre_diff: Option<CentreDiffParams>,
}

#[derive(Debug, Clone, Copy)]
struct AxleDrive<'a> {
    stiffness: [f64; 2],
    damping: [f64; 2],
    spider_inertia: f64,
    lsd: Option<&'a LsdParams>,
}

impl<'a> AxleDrive<'a> {
    fn new(
        stiffness: PerShaft,
        damping: PerShaft,
        lengths: Option<[f64; 2]>,
        diameters: Option<[f64; 2]>,
        spider_inertia: f64,
        lsd: Option<&'a LsdParams>,
    ) -> Self {
        let share = shaft_share(lengths, diameters);
        let k = stiffness.each(share);
        let c = match (damping, stiffness) {
            (PerShaft::Both(c), PerShaft::Each(_)) => {
                let sum = k[0] + k[1];
                k.map(|ki| c * ki / sum)
            }
            _ => damping.each(share),
        };
        Self { stiffness: k, damping: c, spider_inertia, lsd }
    }

    fn common_stiffness(&self) -> f64 {
        let [l, r] = self.stiffness;
        4.0 * l * r / (l + r)
    }
}

impl DrivetrainParams {
    pub fn validate(&self) -> Result<(), String> {
        let e = &self.engine;
        let g = &self.gearbox;
        let d = &self.driveline;
        let c = &self.clutch;
        let curve_ok = e.torque_curve.len() >= 2 && e.torque_curve.windows(2).all(|w| w[1][0] > w[0][0]);
        let lsd_valid = |l: &Option<LsdParams>| l.as_ref().is_none_or(|l| l.preload >= 0.0 && l.power_ramp >= 0.0 && l.coast_ramp >= 0.0);
        let lsd_ok = lsd_valid(&self.lsd) && lsd_valid(&self.front_lsd);
        let awd = d.layout == DriveLayout::All;
        let centre_ok = self.centre_diff.as_ref().is_none_or(|c| {
            (0.0..=1.0).contains(&c.front_share)
                && c.preload >= 0.0
                && c.power_ramp >= 0.0
                && c.coast_ramp >= 0.0
                && c.viscous >= 0.0
                && c.front_ratio > 0.0
                && c.front_stiffness.is_none_or(|k| k.all(|k| k > 0.0))
                && c.front_damping.is_none_or(|c| c.all(|c| c >= 0.0))
        });
        let shafts_ok = |stiffness: PerShaft, lengths: Option<[f64; 2]>, diameters: Option<[f64; 2]>| {
            let sized = lengths.is_none_or(|l| l.iter().all(|&l| l > 0.0)) && diameters.is_none_or(|d| d.iter().all(|&d| d > 0.0));
            sized && (lengths.is_none() || matches!(stiffness, PerShaft::Both(_))) && (diameters.is_none() || lengths.is_some())
        };
        let front_shafts_ok = self
            .centre_diff
            .as_ref()
            .is_none_or(|c| shafts_ok(c.front_stiffness.unwrap_or(d.stiffness), c.front_shaft_lengths, c.front_shaft_diameters));
        let compression_ok = e.compression.as_ref().is_none_or(|c| {
            (1..=16).contains(&c.cylinders)
                && c.displacement > 0.0
                && c.ratio > 1.0
                && (0.0..1.0).contains(&c.loss)
                && (1.0..=5.0).contains(&c.intake_pressure)
                && (-20.0..=60.0).contains(&c.spark_advance)
        });
        let checks = [
            (e.inertia > 0.0, "engine.inertia must be > 0"),
            (e.idle_rpm > 0.0 && e.rev_limit_rpm > e.idle_rpm, "engine rpm range invalid"),
            (e.starter.torque > 0.0, "engine.starter.torque must be > 0"),
            (
                e.starter.fire_rpm > 0.0 && e.starter.fire_rpm < 0.3 * e.idle_rpm && e.starter.free_rpm > e.starter.fire_rpm,
                "engine.starter needs 0 < fire_rpm < 30 % of idle and free_rpm > fire_rpm",
            ),
            (curve_ok, "engine.torque_curve needs >= 2 points with ascending rpm"),
            (c.max_torque > 0.0, "clutch.max_torque must be > 0"),
            (c.auto_engage_rpm[1] > c.auto_engage_rpm[0], "clutch.auto_engage_rpm must ascend"),
            (
                (0.0..=1.0).contains(&c.pedal_travel[0]) && c.pedal_travel[1] > c.pedal_travel[0] && c.pedal_travel[1] <= 1.0,
                "clutch.pedal_travel must ascend within 0..=1",
            ),
            (!g.ratios.is_empty() && g.ratios.iter().all(|&r| r > 0.0), "gearbox.ratios must be > 0"),
            (g.reverse_ratio > 0.0, "gearbox.reverse_ratio must be > 0"),
            (g.final_drive > 0.0, "gearbox.final_drive must be > 0"),
            (g.shift_time >= 0.0 && g.engage_time >= 0.0, "shift timings must be >= 0"),
            (g.input_inertia > 0.0, "gearbox.input_inertia must be > 0"),
            (g.input_drag[0] >= 0.0 && g.input_drag[1] >= 0.0, "gearbox.input_drag must be >= 0"),
            (g.dog_bounce_energy.is_none_or(|e| e > 0.0), "gearbox.dog_bounce_energy must be > 0"),
            (
                g.barrel.as_ref().is_none_or(|b| b.ratchet_energy > 0.0 && b.blip_wait >= 0.0),
                "gearbox.barrel needs ratchet_energy > 0 and blip_wait >= 0",
            ),
            (g.shift != ShiftMode::Sequential || g.barrel.is_some(), "gearbox.shift = \"sequential\" needs a [gearbox.barrel]"),
            (
                compression_ok,
                "engine.compression needs 1-16 cylinders, displacement > 0, ratio > 1, loss in [0, 1), intake_pressure 1-5 bar and spark_advance -20..60 deg",
            ),
            (
                e.turbo.as_ref().is_none_or(TurboParams::validate),
                "engine.turbo needs na_share in (0, 1), 0 < threshold_rpm < full_boost_rpm and spool_time, decay_time > 0",
            ),
            (
                {
                    let o = &self.engine.oil;
                    o.warm > ZERO_CELSIUS
                        && o.viscosity[0] > o.viscosity[1]
                        && o.viscosity[1] > 0.0
                        && o.friction_exponent >= 0.0
                        && o.heat_capacity > 0.0
                        && o.heat_share >= 0.0
                        && o.cooling >= 0.0
                        && o.fast_idle >= 0.0
                },
                "engine.oil needs warm above 0 degC, viscosity [at 40, at 100 degC] falling and > 0, friction_exponent, heat_share, cooling and fast_idle >= 0 and heat_capacity > 0",
            ),
            (
                d.inertia > 0.0 && d.stiffness.all(|k| k > 0.0) && d.damping.all(|c| c >= 0.0),
                "driveline inertia/stiffness/damping invalid",
            ),
            (
                shafts_ok(d.stiffness, d.shaft_lengths, d.shaft_diameters) && front_shafts_ok,
                "shaft_lengths and shaft_diameters must be > 0, need a stiffness for both shafts together to split (not [left, right]), and diameters need lengths",
            ),
            (
                d.spider_inertia >= 0.0 && self.centre_diff.as_ref().is_none_or(|c| c.front_spider_inertia >= 0.0),
                "spider_inertia and front_spider_inertia must be >= 0",
            ),
            (d.efficiency > 0.0 && d.efficiency <= 1.0, "driveline.efficiency must be in (0, 1]"),
            (d.drag[0] >= 0.0 && d.drag[1] >= 0.0, "driveline.drag must be >= 0"),
            (lsd_ok, "lsd preload and ramps must be >= 0"),
            (!awd || self.centre_diff.is_some(), "driveline.layout = \"all\" needs a [centre_diff]"),
            (awd || self.centre_diff.is_none(), "[centre_diff] is only for driveline.layout = \"all\""),
            (
                awd || self.front_lsd.is_none(),
                "[front_lsd] is only for driveline.layout = \"all\" ([lsd] is the driven axle's)",
            ),
            (
                centre_ok,
                "centre_diff: front_share must be in [0, 1], preload, ramps and viscous >= 0, front_ratio and front_stiffness > 0, front_damping >= 0",
            ),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err((*msg).to_owned()),
            None => c.validate().map_err(str::to_owned),
        }
    }

    pub fn full_throttle_torque(&self, rpm: f64) -> f64 {
        let c = &self.engine.torque_curve;
        if rpm <= c[0][0] {
            return c[0][1];
        }
        for w in c.windows(2) {
            if rpm <= w[1][0] {
                let a = (rpm - w[0][0]) / (w[1][0] - w[0][0]);
                return w[0][1] + a * (w[1][1] - w[0][1]);
            }
        }
        c[c.len() - 1][1]
    }

    pub fn friction_torque(&self, rpm: f64) -> f64 {
        let [a, b] = self.engine.friction;
        a + b * rpm.max(0.0)
    }

    pub fn layout(&self) -> DriveLayout {
        self.driveline.layout
    }

    fn axle(&self, axle: usize) -> AxleDrive<'_> {
        let d = &self.driveline;
        match (d.layout, &self.centre_diff) {
            (DriveLayout::All, Some(c)) if axle == 0 => AxleDrive::new(
                c.front_stiffness.unwrap_or(d.stiffness),
                c.front_damping.unwrap_or(d.damping),
                c.front_shaft_lengths,
                c.front_shaft_diameters,
                c.front_spider_inertia,
                self.front_lsd.as_ref(),
            ),
            _ => AxleDrive::new(d.stiffness, d.damping, d.shaft_lengths, d.shaft_diameters, d.spider_inertia, self.lsd.as_ref()),
        }
    }

    pub fn shaft_stiffness(&self) -> [f64; 4] {
        std::array::from_fn(|i| self.axle(i / 2).stiffness[i % 2])
    }

    pub fn common_stiffness(&self) -> f64 {
        self.axle(usize::from(self.driveline.layout != DriveLayout::Front)).common_stiffness()
    }

    pub fn shunt_stiffness(&self) -> f64 {
        match (self.driveline.layout, &self.centre_diff) {
            (DriveLayout::All, Some(c)) => {
                let kf = self.axle(0).common_stiffness() / (c.front_ratio * c.front_ratio);
                let kr = self.axle(1).common_stiffness();
                if c.has_clutch() {
                    kf + kr
                } else {
                    let s = c.front_share;
                    1.0 / (s * s / kf + (1.0 - s) * (1.0 - s) / kr)
                }
            }
            _ => self.common_stiffness(),
        }
    }

    pub fn forward_gears(&self) -> i32 {
        self.gearbox.ratios.len() as i32
    }

    pub fn overall_ratio(&self, gear: i32) -> f64 {
        let g = &self.gearbox;
        match gear {
            REVERSE => -g.reverse_ratio * g.final_drive,
            1.. => g.ratios.get(gear as usize - 1).map_or(0.0, |r| r * g.final_drive),
            _ => 0.0,
        }
    }

    pub(crate) fn legacy_debug(&self) -> String {
        let mut text = format!("{self:?}");
        if self.clutch.thermal.is_none() {
            text = text.replacen(", thermal: None", "", 1);
        }
        text = text.replacen(", lining_mm: None, wear_mm_per_mj_by_temperature_c: None, clamp_by_wear_mm: None", "", 1);
        if self.clutch.friction.is_none() {
            text = text.replacen(", friction: None", "", 1);
        }
        if self.gearbox.shift == ShiftMode::Either {
            text = text.replacen(", shift: Either", "", 1);
        }
        if self.engine.turbo.is_none() {
            text = text.replacen(", turbo: None", "", 1);
        }
        text
    }

    pub fn pedal_engagement(&self, pedal: f64) -> f64 {
        let [engaged, free] = self.clutch.pedal_travel;
        ((free - pedal) / (free - engaged)).clamp(0.0, 1.0)
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct DrivetrainOutput {
    pub rpm: f64,
    pub mean_rpm: f64,
    pub gear: i32,
    pub engine_torque: f64,
    pub indicated_power: f64,
    pub starter_torque: f64,
    pub compression_torque: f64,
    pub firing_torque: f64,
    pub crank_angle: f64,
    pub clutch_torque: f64,
    pub clutch_slip_rpm: f64,
    pub clutch_power: f64,
    pub input_rpm: f64,
    pub dog_impulse: f64,
    pub dog_energy: f64,
    pub dog_bounce: bool,
    pub dog_ratchet: bool,
    pub knocked_out: bool,
    pub shaft_torque: f64,
    pub axle_torques: [f64; 2],
    pub wheel_torques: [f64; 4],
    pub predicted_wheel_omegas: [f64; 4],
    pub lsd_torque: [f64; 2],
    pub spider_omega: [f64; 2],
    pub centre_torque: f64,
    pub centre_locked: bool,
    pub loss_power: f64,
    pub limiter: bool,
    pub ignition_cut: bool,
    pub grinding: bool,
    pub stalled: bool,
    pub cranking: bool,
    pub boost: f64,
    pub wastegate: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Shift {
    target: i32,
    up: bool,
    remaining: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EngineState {
    Running,
    Starting,
    Stalled,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct AxleState {
    twist: f64,
    twist_diff: f64,
    lsd_torque: f64,
    lsd_locked: bool,
    spider_omega: f64,
    input_omega: f64,
    start_rate: f64,
    rate: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct Drivetrain {
    omega: f64,
    input_omega: f64,
    gear_node_omega: f64,
    axles: [AxleState; 2],
    gear: i32,
    shift: Option<Shift>,
    since_engage: f64,
    clutch_ramp: bool,
    lever: Option<i32>,
    last_clutch_torque: f64,
    clutch_stuck: bool,
    engine: EngineState,
    starter: bool,
    auto_start: bool,
    fuel: bool,
    crank_angle: f64,
    bounced_slot: Option<i32>,
    last_dog: (f64, f64),
    dog_bounces: u32,
    dog_ratchets: u32,
    sweeps: Sweeps,
    oil_temperature: f64,
    clutch_temperature: f64,
    clutch_lining: Option<f64>,
    ambient: f64,
    since_tdc: f64,
    wheel_friction: [f64; 4],
    charges: Charges,
    turbo: TurboState,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum WheelHold {
    Free,
    Held,
    Slipping(f64),
}

#[derive(Debug, Clone, Copy)]
struct Sweeps {
    steps: [(f64, f64); SWEEPS],
    next: usize,
    len: usize,
}

const SWEEPS: usize = 64;

impl Sweeps {
    fn new() -> Self {
        Self { steps: [(0.0, 0.0); SWEEPS], next: 0, len: 0 }
    }

    fn push(&mut self, angle: f64, dt: f64) {
        self.steps[self.next] = (angle, dt);
        self.next = (self.next + 1) % SWEEPS;
        self.len = (self.len + 1).min(SWEEPS);
    }

    fn mean(&self, interval: f64) -> Option<f64> {
        let (mut angle, mut time) = (0.0f64, 0.0f64);
        for k in 0..self.len {
            let (a, t) = self.steps[(self.next + SWEEPS - 1 - k) % SWEEPS];
            if angle.abs() + a.abs() >= interval && a.abs() > 0.0 {
                let share = (interval - angle.abs()) / a.abs();
                return Some((angle + share * a) / (time + share * t));
            }
            angle += a;
            time += t;
        }
        (time > 0.0).then(|| angle / time)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Engagement {
    impulse: f64,
    energy: f64,
    bounced: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum DiffClutch {
    Free(f64),
    Held,
}

#[derive(Debug, Clone, Copy)]
struct DiffStep {
    k_theta: f64,
    dk_theta_d: f64,
    p: f64,
    kk: f64,
    qt: f64,
    qd: f64,
    kd: f64,
    rate0: f64,
    coupled: bool,
    spider_inertia: f64,
    spider_omega: f64,
    mean_free: f64,
    half_free: f64,
    c_d: f64,
    c_t: f64,
    dt: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct WheelEnd {
    a: f64,
    b: f64,
}

impl WheelEnd {
    fn new(omega: f64, load: f64, inertia: f64, friction: f64, hold: WheelHold, dt: f64) -> Self {
        match hold {
            WheelHold::Free => Self { a: omega - dt * load / inertia, b: dt / inertia },
            WheelHold::Held => Self { a: 0.0, b: 0.0 },
            WheelHold::Slipping(sign) => Self { a: omega - dt * (load + sign * friction) / inertia, b: dt / inertia },
        }
    }
}

impl DiffStep {
    fn new(ax: &AxleDrive, state: &AxleState, rate0: f64, wheels: [WheelEnd; 2], dt: f64) -> Self {
        let [kl, kr] = ax.stiffness;
        let [cl, cr] = ax.damping;
        let (k, dk) = (kl + kr, kl - kr);
        let (c, dc) = (cl + cr, cl - cr);
        let kk = 0.5 * (0.5 * k * dt + c);
        let qd = 0.5 * (0.5 * dk * dt + dc);
        let [l, r] = wheels;
        Self {
            k_theta: k * state.twist + kk * rate0,
            dk_theta_d: dk * state.twist_diff,
            p: dk * state.twist + k * state.twist_diff + qd * rate0,
            kk,
            qt: dk * dt + dc,
            qd,
            kd: k * dt + c,
            rate0,
            coupled: dk != 0.0 || dc != 0.0,
            spider_inertia: ax.spider_inertia,
            spider_omega: state.spider_omega,
            mean_free: 0.5 * (l.a + r.a),
            half_free: 0.5 * (l.a - r.a),
            c_d: 0.25 * (l.b + r.b),
            c_t: 0.25 * (l.b - r.b),
            dt,
        }
    }

    fn diff_torque(&self, clutch: DiffClutch) -> (f64, f64, f64) {
        let dt = self.dt;
        let jd = self.spider_inertia;
        let r = -self.half_free;
        let den = 1.0 + self.kd * self.c_d;
        match clutch {
            DiffClutch::Free(f) if jd == 0.0 => (f, 0.0, 0.0),
            DiffClutch::Free(f) => {
                let r = r + self.spider_omega + dt * f / jd;
                let den = den + self.kd * dt / jd;
                ((self.p + self.kd * r) / den, self.qd / den, -self.kd * self.c_t / den)
            }
            DiffClutch::Held => ((self.p + self.kd * r) / den, self.qd / den, -self.kd * self.c_t / den),
        }
    }

    fn shaft_torque(&self, clutch: DiffClutch) -> (f64, f64) {
        if !self.coupled {
            return (self.k_theta, self.kk);
        }
        let (d0, d1, d2) = self.diff_torque(clutch);
        let own = 1.0 - self.qt * d2 / self.kd;
        (
            (self.k_theta + self.dk_theta_d + self.qt * (d0 - self.p) / self.kd) / own,
            (self.kk + self.qt * (d1 - self.qd) / self.kd) / own,
        )
    }

    fn response(&self, clutch: DiffClutch) -> (f64, f64) {
        let (s0, kke) = self.shaft_torque(clutch);
        let (d0, d1, d2) = self.diff_torque(clutch);
        let g = 1.0 + self.c_t * d1;
        (self.mean_free + self.c_t * d0 - g * s0 / kke, g / kke + self.c_d + self.c_t * d2)
    }

    fn solve(&self, clutch: DiffClutch, rate: f64, shaft: f64) -> (f64, f64, f64) {
        let (d0, d1, d2) = self.diff_torque(clutch);
        let d = d0 + d1 * rate + d2 * shaft;
        let twist_rate = (d - self.p - self.qd * rate) / self.kd;
        match clutch {
            DiffClutch::Held => (d, d - self.spider_inertia * self.spider_omega / self.dt, 0.0),
            DiffClutch::Free(f) => (d, f, twist_rate + self.half_speed(shaft, d)),
        }
    }

    fn half_speed(&self, shaft: f64, diff: f64) -> f64 {
        self.half_free + self.c_t * shaft + self.c_d * diff
    }

    fn mean_speed(&self, shaft: f64, diff: f64) -> f64 {
        self.mean_free + self.c_d * shaft + self.c_t * diff
    }

    fn modes_coupled(&self) -> bool {
        self.coupled || self.c_t != 0.0
    }
}

impl Drivetrain {
    pub fn new(params: &DrivetrainParams) -> Self {
        let omega = params.engine.idle_rpm * RPM_TO_RAD_S;
        let oil_temperature = params.engine.oil.warm;
        let charges = params.engine.compression.as_ref().map_or([Charge::FULL; MAX_CYLINDERS], |c| c.fresh_charges(0.0));
        Self {
            omega,
            input_omega: 0.0,
            gear_node_omega: 0.0,
            axles: [AxleState::default(); 2],
            gear: 1,
            shift: None,
            since_engage: f64::INFINITY,
            clutch_ramp: true,
            lever: None,
            last_clutch_torque: 0.0,
            clutch_stuck: false,
            engine: EngineState::Running,
            starter: false,
            auto_start: true,
            fuel: true,
            crank_angle: 0.0,
            bounced_slot: None,
            last_dog: (0.0, 0.0),
            dog_bounces: 0,
            dog_ratchets: 0,
            sweeps: Sweeps::new(),
            oil_temperature,
            clutch_temperature: ZERO_CELSIUS + 20.0,
            clutch_lining: params.clutch.new_lining(),
            ambient: ZERO_CELSIUS + 20.0,
            since_tdc: 0.0,
            wheel_friction: [0.0; 4],
            charges,
            turbo: TurboState::default(),
        }
    }

    pub fn oil_temperature(&self) -> f64 {
        self.oil_temperature
    }

    pub fn set_oil_temperature(&mut self, params: &DrivetrainParams, temperature: f64) {
        self.oil_temperature = temperature.min(params.engine.oil.warm);
    }

    pub fn clutch_temperature(&self) -> f64 {
        self.clutch_temperature
    }

    pub(crate) fn legacy_debug(&self, params: &DrivetrainParams) -> String {
        let mut text = format!("{self:?}");
        if params.clutch.thermal.is_none() {
            text = text.replacen(&format!(", clutch_temperature: {:?}", self.clutch_temperature), "", 1);
        }
        if self.clutch_lining.is_none() {
            text = text.replacen(", clutch_lining: None", "", 1);
        }
        if params.clutch.friction.is_none() {
            text = text.replacen(&format!(", clutch_stuck: {:?}", self.clutch_stuck), "", 1);
        }
        if params.engine.turbo.is_none() {
            text = text.replacen(&format!(", turbo: {:?}", self.turbo), "", 1);
        }
        text
    }

    pub fn turbo(&self) -> TurboState {
        self.turbo
    }

    pub fn set_clutch_temperature(&mut self, temperature: f64) {
        self.clutch_temperature = temperature;
    }

    pub fn clutch_lining(&self) -> Option<f64> {
        self.clutch_lining
    }

    pub fn set_clutch_lining(&mut self, lining: Option<f64>) {
        if let (Some(l), Some(s)) = (&mut self.clutch_lining, lining) {
            *l = s.max(0.0);
        }
    }

    pub fn set_ambient_temperature(&mut self, temperature: f64) {
        self.ambient = temperature;
    }

    pub fn ambient_temperature(&self) -> f64 {
        self.ambient
    }

    pub fn set_wheel_friction(&mut self, friction: [f64; 4]) {
        self.wheel_friction = friction.map(|f| f.max(0.0));
    }

    pub fn stop_engine(&mut self, params: &DrivetrainParams) {
        self.engine = EngineState::Stalled;
        self.omega = 0.0;
        self.sweeps = Sweeps::new();
        if let Some(c) = &params.engine.compression {
            self.charges = c.leaked_charges(self.crank_angle);
        }
    }


    pub fn gear(&self) -> i32 {
        self.gear
    }

    pub fn rpm(&self) -> f64 {
        self.omega / RPM_TO_RAD_S
    }

    pub fn mean_rpm(&self, params: &DrivetrainParams) -> f64 {
        let mean = params.engine.compression.as_ref().and_then(|c| self.sweeps.mean(CYCLE / f64::from(c.cylinders)));
        mean.map_or(self.rpm(), |w| w / RPM_TO_RAD_S)
    }

    pub fn input_rpm(&self) -> f64 {
        self.input_omega / RPM_TO_RAD_S
    }

    pub fn crank_angle(&self) -> f64 {
        self.crank_angle
    }

    pub fn last_dog(&self) -> (f64, f64) {
        self.last_dog
    }

    pub fn dog_bounces(&self) -> u32 {
        self.dog_bounces
    }

    pub fn dog_ratchets(&self) -> u32 {
        self.dog_ratchets
    }

    pub fn knocked_out(&self) -> bool {
        self.bounced_slot.is_some() && self.bounced_slot == self.lever
    }

    pub fn spider_omegas(&self) -> [f64; 2] {
        self.axles.map(|a| a.spider_omega)
    }

    pub fn twist(&self, axle: usize) -> f64 {
        self.axles[axle].twist
    }

    pub fn twists(&self) -> [f64; 4] {
        std::array::from_fn(|i| {
            let a = &self.axles[i / 2];
            if i % 2 == 0 { a.twist + a.twist_diff } else { a.twist - a.twist_diff }
        })
    }

    pub fn stalled(&self) -> bool {
        self.engine == EngineState::Stalled
    }

    pub fn set_starter(&mut self, pressed: bool) {
        self.starter = pressed;
    }

    pub fn set_auto_start(&mut self, on: bool) {
        self.auto_start = on;
    }

    pub fn auto_start(&self) -> bool {
        self.auto_start
    }

    pub fn set_fuel_supply(&mut self, on: bool) {
        self.fuel = on;
    }

    pub fn match_speed(&mut self, params: &DrivetrainParams, carrier_omega: f64) {
        let n = params.forward_gears();
        let gear = (1..=n)
            .rev()
            .find(|&g| carrier_omega * params.overall_ratio(g) / RPM_TO_RAD_S >= 3500.0)
            .unwrap_or(1);
        self.gear = gear;
        self.shift = None;
        self.since_engage = f64::INFINITY;
        self.clutch_ramp = true;
        self.gear_node_omega = carrier_omega;
        self.input_omega = carrier_omega * params.overall_ratio(gear);
        self.axles = [AxleState::default(); 2];
        self.last_clutch_torque = 0.0;
        self.clutch_stuck = false;
        self.engine = if self.fuel { EngineState::Running } else { EngineState::Stalled };
        self.bounced_slot = None;
        if self.lever.is_some() {
            self.lever = Some(gear);
        }
        let idle = params.engine.idle_rpm * RPM_TO_RAD_S;
        self.omega = self.input_omega.max(idle);
        self.sweeps = Sweeps::new();
    }

    pub fn shift_up(&mut self, params: &DrivetrainParams) {
        self.request_shift(params, true);
    }

    pub fn shift_down(&mut self, params: &DrivetrainParams) {
        self.request_shift(params, false);
    }

    fn request_shift(&mut self, params: &DrivetrainParams, up: bool) {
        if self.lever.is_some() || self.shift.is_some() || self.since_engage < params.gearbox.engage_time {
            return;
        }
        let n = params.forward_gears();
        let slow = self.gear_node_omega.abs() < SEQUENTIAL_LOCKOUT_SPEED;
        let target = match (up, self.gear) {
            (true, g) => (g + 1).min(n),
            (false, g) if g > 1 => g - 1,
            (false, g) if slow => (g - 1).max(REVERSE),
            (false, g) => g,
        };
        if target != self.gear {
            self.shift = Some(Shift { target, up, remaining: params.gearbox.shift_time });
            self.gear = NEUTRAL;
        }
    }

    pub fn set_lever(&mut self, params: &DrivetrainParams, lever: Option<i32>) {
        self.lever = lever.map(|g| g.clamp(REVERSE, params.forward_gears()));
        if self.lever.is_some() {
            self.shift = None;
        } else {
            self.bounced_slot = None;
        }
    }

    fn can_engage(&self, params: &DrivetrainParams, target: i32, clutch_pedal: Option<f64>) -> bool {
        if target == REVERSE && self.gear_node_omega.abs() >= SEQUENTIAL_LOCKOUT_SPEED {
            return false;
        }
        let Some(pedal) = clutch_pedal else {
            return true;
        };
        if params.pedal_engagement(pedal) <= DOG_FREE_ENGAGEMENT {
            return true;
        }
        let across = self.input_omega - params.overall_ratio(target) * self.gear_node_omega;
        across.abs() < DOG_MATCH_RPM * RPM_TO_RAD_S
    }

    fn engage_dogs(&mut self, params: &DrivetrainParams) -> Engagement {
        let g = params.overall_ratio(self.gear);
        let ii = params.gearbox.input_inertia;
        let ig = params.driveline.inertia;
        let across = self.input_omega - g * self.gear_node_omega;
        let reduced = ii * ig / (ig + g * g * ii);
        let energy = 0.5 * reduced * across * across;
        let gb = &params.gearbox;
        let limit = if self.lever.is_some() { gb.dog_bounce_energy } else { gb.barrel.as_ref().map(|b| b.ratchet_energy) };
        if let Some(limit) = limit
            && energy > limit
        {
            let at_input = across.signum() * (2.0 * reduced * limit).sqrt();
            self.input_omega -= at_input / ii;
            self.gear_node_omega += g * at_input / ig;
            self.gear = NEUTRAL;
            return Engagement { impulse: g * at_input, energy, bounced: true };
        }
        let wg = (ig * self.gear_node_omega + g * ii * self.input_omega) / (ig + g * g * ii);
        let impulse = ig * (wg - self.gear_node_omega);
        self.gear_node_omega = wg;
        self.input_omega = g * wg;
        Engagement { impulse, energy, bounced: false }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        params: &DrivetrainParams,
        throttle: f64,
        clutch_pedal: Option<f64>,
        wheel_omegas: [f64; 4],
        load_torques: [f64; 4],
        wheel_inertias: [f64; 4],
        dt: f64,
    ) -> DrivetrainOutput {
        apex_core::profile_scope!("drivetrain step");
        let mut grinding = false;

        let before = self.gear;
        let mut cutting = false;
        let mut blipping = false;
        let mut barrel_up = None;
        let mut blip_to = None;
        if let Some(target) = self.lever {
            if self.bounced_slot.is_some_and(|s| s != target) {
                self.bounced_slot = None;
            }
            if target != self.gear {
                self.gear = NEUTRAL;
                if target != NEUTRAL && self.bounced_slot != Some(target) {
                    if self.can_engage(params, target, clutch_pedal) {
                        self.gear = target;
                        self.since_engage = if clutch_pedal.is_some() { f64::INFINITY } else { 0.0 };
                        self.clutch_ramp = true;
                    } else {
                        grinding = true;
                    }
                }
            }
        } else if let Some(mut s) = self.shift {
            s.remaining -= dt;
            let barrel = params.gearbox.barrel.as_ref();
            let wants = params.overall_ratio(s.target) * self.gear_node_omega;
            let matched = match barrel {
                Some(b) if !s.up && s.target > NEUTRAL => {
                    blip_to = Some(wants);
                    self.omega >= wants - DOG_MATCH_RPM * RPM_TO_RAD_S || -s.remaining >= b.blip_wait
                }
                _ => true,
            };
            if s.remaining <= 0.0 && matched {
                self.gear = s.target;
                self.shift = None;
                self.since_engage = 0.0;
                self.clutch_ramp = params.gearbox.barrel.is_none();
                barrel_up = Some(s.up);
            } else {
                cutting = s.up;
                blipping = !s.up;
                self.shift = Some(s);
            }
        }
        self.since_engage += dt;
        let mut ratchet = false;
        let dogs = if self.gear != NEUTRAL && self.gear != before {
            let target = self.gear;
            let dogs = self.engage_dogs(params);
            if dogs.bounced && self.lever.is_some() {
                self.dog_bounces += 1;
                self.bounced_slot = Some(target);
            } else if dogs.bounced {
                self.dog_ratchets += 1;
                ratchet = true;
                let up = barrel_up.unwrap_or(true);
                self.shift = Some(Shift { target, up, remaining: 0.0 });
                cutting = up;
                blipping = !up;
            }
            self.last_dog = (dogs.impulse, dogs.energy);
            dogs
        } else {
            Engagement { impulse: 0.0, energy: 0.0, bounced: false }
        };

        if !self.fuel {
            self.engine = EngineState::Stalled;
        }
        let p = &params;
        let idle = p.engine.idle_rpm * RPM_TO_RAD_S;
        let in_gear = self.gear != NEUTRAL;
        let g = p.overall_ratio(self.gear);

        let engagement = match clutch_pedal {
            Some(pedal) => p.pedal_engagement(pedal),
            None => {
                let [lo, hi] = p.clutch.auto_engage_rpm;
                let driving = (self.omega.max(self.input_omega) / RPM_TO_RAD_S - lo) / (hi - lo);
                smoothstep(driving.clamp(0.0, 1.0))
            }
        };
        let ramp = if self.clutch_ramp && p.gearbox.engage_time > 0.0 {
            (self.since_engage / p.gearbox.engage_time).min(1.0)
        } else {
            1.0
        };
        let clamp = p.clutch.capacity(self.clutch_temperature, self.clutch_lining) * engagement * ramp;
        let clutch_free = !in_gear || clamp <= DOG_FREE_ENGAGEMENT * p.clutch.max_torque;
        let slip_rpm = (self.omega - self.input_omega) / RPM_TO_RAD_S;
        let slide = clamp * p.clutch.friction_ratio(false, slip_rpm);
        let hold = clamp * p.clutch.friction_ratio(self.clutch_stuck, slip_rpm);
        let grip = |lock: f64| if lock.abs() <= hold { lock } else { slide.copysign(lock) };

        let cranking = self.starter || (self.auto_start && self.fuel && self.engine != EngineState::Running && clutch_free);
        let st = &p.engine.starter;
        let starter_torque =
            if cranking { st.torque * (1.0 - self.omega / (st.free_rpm * RPM_TO_RAD_S)).clamp(0.0, 1.0) } else { 0.0 };

        let rpm = self.rpm();
        let ecu_rpm = self.mean_rpm(params);
        let limiter = ecu_rpm >= p.engine.rev_limit_rpm;
        let oil = &p.engine.oil;
        let idle_target = p.engine.idle_rpm * oil.idle_factor(self.oil_temperature);
        let authority = (0.5 * oil.friction_factor(self.oil_temperature)).min(1.0);
        let idle_assist = ((idle_target - ecu_rpm) / 100.0 * 0.5).clamp(0.0, authority);
        let mut th = throttle.clamp(0.0, 1.0).max(idle_assist);
        if blipping {
            th = match blip_to {
                Some(w) => th.max(((w - self.omega) / (200.0 * RPM_TO_RAD_S)).clamp(0.0, 1.0)),
                None => th.max(0.5),
            };
        }
        if cutting || limiter {
            th = 0.0;
        }
        let friction = p.friction_torque(rpm) * p.engine.oil.friction_factor(self.oil_temperature);
        let running = self.engine != EngineState::Stalled;
        let boost = self.turbo.boost;
        let (engine_torque, indicated) = if !running {
            (-friction * (self.omega / DRAG_SMOOTHING).ptanh(), 0.0)
        } else {
            let curve = match &p.engine.turbo {
                Some(t) => p.full_throttle_torque(rpm) * t.torque_share(boost),
                None => p.full_throttle_torque(rpm),
            };
            let indicated = th * (curve + friction);
            (indicated - friction, indicated)
        };
        if let Some(t) = &p.engine.turbo {
            t.step(&mut self.turbo, rpm, if running { th } else { 0.0 }, dt);
        }
        let compression = match &p.engine.compression {
            Some(c) if self.engine == EngineState::Stalled => Some(c.gas_torque(self.crank_angle, self.omega * dt, &self.charges)),
            _ => None,
        };
        let firing = match &p.engine.compression {
            Some(c) if c.firing_pulses && self.engine != EngineState::Stalled => {
                let peak = p.engine.torque_curve.iter().map(|q| q[1]).fold(0.0, f64::max);
                let share = match &p.engine.turbo {
                    Some(_) => boost,
                    None => p.full_throttle_torque(rpm) / peak,
                };
                let intake = c.intake(th, share);
                c.firing_ripple(self.crank_angle, self.omega * dt, indicated, intake)
            }
            _ => 0.0,
        };
        let crank_torque = match compression {
            Some(gas) => engine_torque + starter_torque + gas,
            None => engine_torque + starter_torque + firing,
        };

        let d = &p.driveline;
        let ie = p.engine.inertia;
        let ii = p.gearbox.input_inertia;
        let ig = if in_gear { d.inertia + g * g * ii } else { d.inertia };
        let wg = self.gear_node_omega;
        let drag = (d.drag[0] + d.drag[1] * wg.abs()) * (wg / DRAG_SMOOTHING).ptanh();

        let (omega, input_omega, last_clutch) = (self.omega, self.input_omega, self.last_clutch_torque);
        let clutch_for = |a: f64, b: f64| -> (f64, f64, f64) {
            if in_gear {
                let slip = omega - g * wg;
                let lock = |gf: f64| {
                    (slip / dt + crank_torque / ie + g * (a + drag) / ig) / (1.0 / ie + g * gf * (1.0 - b) / ig)
                };
                let eta = d.efficiency;
                let forward = omega >= 0.0;
                let gf_for = |tc: f64| if (tc >= 0.0) == forward { g * eta } else { g / eta };
                let first = gf_for(last_clutch);
                let mut gf = first;
                let mut tc = lock(gf);
                if gf_for(tc) != first {
                    gf = gf_for(tc);
                    tc = lock(gf);
                    if gf_for(tc) != gf {
                        gf = g;
                        tc = lock(gf);
                    }
                }
                let tc = grip(tc);
                (tc, gf * tc, 0.0)
            } else {
                let wi = input_omega;
                let [da, db] = p.gearbox.input_drag;
                let input_drag = (da + db * wi.abs()) * (wi / DRAG_SMOOTHING).ptanh();
                let lock = ((omega - wi) / dt + crank_torque / ie + input_drag / ii) / (1.0 / ie + 1.0 / ii);
                (grip(lock), 0.0, input_drag)
            }
        };

        let diffs_for = |holds: [WheelHold; 4]| -> [DiffStep; 2] {
            std::array::from_fn(|x| {
                let (l, r) = (2 * x, 2 * x + 1);
                let wheels = [l, r].map(|j| {
                    WheelEnd::new(wheel_omegas[j], load_torques[j], wheel_inertias[j], self.wheel_friction[j], holds[j], dt)
                });
                let rate0 =
                    if d.layout == DriveLayout::All { self.axles[x].rate } else { wg - 0.5 * (wheel_omegas[l] + wheel_omegas[r]) };
                DiffStep::new(&p.axle(x), &self.axles[x], rate0, wheels, dt)
            })
        };
        let lsds = [0, 1].map(|x| p.axle(x).lsd.filter(|_| d.layout.drives(x)));

        type Solution = (f64, f64, f64, f64, [f64; 2], [f64; 2], (f64, bool));
        let solve = |clutches: [DiffClutch; 2], diffs: &[DiffStep; 2]| -> Solution {
            let mut axle_torques = [0.0; 2];
            let mut axle_omegas = [0.0; 2];
            let mut centre = (0.0, false);
            let (clutch, tg, input_drag, shaft) = match (d.layout, &p.centre_diff) {
                (DriveLayout::All, Some(cd)) => {
                    let rho = cd.front_ratio;
                    let ((alpha_f, beta_f), (alpha_r, beta_r)) = (diffs[0].response(clutches[0]), diffs[1].response(clutches[1]));
                    let (alpha_f, beta_f) = (rho * alpha_f, rho * rho * beta_f);
                    let sf = cd.front_share;
                    let sr = 1.0 - sf;
                    let dd = sf * sf * beta_f + sr * sr * beta_r + dt / ig;
                    let e = sf * beta_f - sr * beta_r;
                    let f = beta_f + beta_r;
                    let r0 = wg - drag * dt / ig - sf * alpha_f - sr * alpha_r;
                    let da = alpha_f - alpha_r;
                    let held = || {
                        let m = dd - e * e / f;
                        let (a, b) = ((r0 + e * da / f) / m, dt / (ig * m));
                        let (clutch, tg, input_drag) = clutch_for(a, b);
                        let tin = a + b * tg;
                        (clutch, tg, input_drag, tin, -(da + e * tin) / f)
                    };
                    let slipping = |xc: f64| {
                        let cv = cd.viscous;
                        let (pp, q) = ((xc - cv * da) / (1.0 + cv * f), -cv * e / (1.0 + cv * f));
                        let m = dd + e * q;
                        let (a, b) = ((r0 - e * pp) / m, dt / (ig * m));
                        let (clutch, tg, input_drag) = clutch_for(a, b);
                        let tin = a + b * tg;
                        (clutch, tg, input_drag, tin, pp + q * tin)
                    };
                    let (solution, locked) = if cd.has_clutch() {
                        let h = held();
                        let capacity = cd.capacity(h.3);
                        if h.4.abs() <= capacity {
                            (h, true)
                        } else {
                            let sign = h.4.signum();
                            let slip = at_capacity(capacity, h.4.abs(), |xc| {
                                let s = slipping(sign * xc);
                                (cd.capacity(s.3), s)
                            });
                            (slip, false)
                        }
                    } else {
                        (slipping(0.0), false)
                    };
                    let (clutch, tg, input_drag, tin, x) = solution;
                    let (front, rear) = (sf * tin + x, sr * tin - x);
                    axle_torques = [rho * front, rear];
                    axle_omegas = [(alpha_f + beta_f * front) / rho, alpha_r + beta_r * rear];
                    centre = (x, locked);
                    (clutch, tg, input_drag, tin)
                }
                _ => {
                    let x = usize::from(d.layout != DriveLayout::Front);
                    let (alpha, beta) = diffs[x].response(clutches[x]);
                    let den = beta + dt / ig;
                    let a = (wg - alpha - dt * drag / ig) / den;
                    let b = dt / (ig * den);
                    let (clutch, tg, input_drag) = clutch_for(a, b);
                    let shaft = a + b * tg;
                    axle_torques[x] = shaft;
                    (clutch, tg, input_drag, shaft)
                }
            };
            (clutch, tg, input_drag, shaft, axle_torques, axle_omegas, centre)
        };
        let rate = |diff: &DiffStep, clutch: DiffClutch, torque: f64| {
            let (s0, kke) = diff.shaft_torque(clutch);
            (torque - s0) / kke
        };
        let classify = |clutches: [DiffClutch; 2], diffs: &[DiffStep; 2], axle_torques: [f64; 2]| {
            let mut next = [WheelHold::Free; 4];
            for x in (0..2).filter(|&x| d.layout.drives(x)) {
                let shaft = axle_torques[x];
                let (diff, ..) = diffs[x].solve(clutches[x], rate(&diffs[x], clutches[x], shaft), shaft);
                for (j, torque) in [(2 * x, 0.5 * (shaft + diff)), (2 * x + 1, 0.5 * (shaft - diff))] {
                    let friction = self.wheel_friction[j];
                    if friction > 0.0 {
                        let free = wheel_omegas[j] + dt * (torque - load_torques[j]) / wheel_inertias[j];
                        let reach = friction * dt / wheel_inertias[j];
                        next[j] = if free.abs() <= reach { WheelHold::Held } else { WheelHold::Slipping(free.signum()) };
                    }
                }
            }
            next
        };

        let lsd_capacity = |x: usize, shaft: f64| {
            lsds[x].map_or(0.0, |lp| lp.preload + if shaft >= 0.0 { lp.power_ramp } else { lp.coast_ramp } * shaft.abs())
        };
        let lsd_clutches = |diffs: &[DiffStep; 2], mut solution: Solution| {
            let mut clutches = lsds.map(|l| if l.is_some() { DiffClutch::Held } else { DiffClutch::Free(0.0) });
            let mut slipping: [Option<(f64, f64, f64)>; 2] = [None; 2];
            let mut coupled = false;
            for x in 0..2 {
                if lsds[x].is_none() {
                    continue;
                }
                let shaft = solution.4[x];
                let (_, hold, _) = diffs[x].solve(DiffClutch::Held, rate(&diffs[x], DiffClutch::Held, shaft), shaft);
                let capacity = lsd_capacity(x, shaft);
                let transfer = 0.5 * hold;
                if transfer.abs() > capacity {
                    clutches[x] = DiffClutch::Free(2.0 * transfer.clamp(-capacity, capacity));
                    slipping[x] = Some((transfer.signum(), transfer.abs(), capacity));
                    coupled |= diffs[x].modes_coupled();
                }
            }
            if coupled {
                let both = slipping.iter().all(Option::is_some);
                for _ in 0..if both { CAPACITY_ITERATIONS } else { 1 } {
                    let mut moved = false;
                    for x in 0..2 {
                        let Some((sign, most, c)) = slipping[x] else { continue };
                        let (next, s) = at_capacity(c, most, |c| {
                            let mut cl = clutches;
                            cl[x] = DiffClutch::Free(2.0 * sign * c);
                            let s = solve(cl, diffs);
                            (lsd_capacity(x, s.4[x]), (c, s))
                        });
                        moved |= (next - c).abs() > 1e-9 * (1.0 + c);
                        slipping[x] = Some((sign, most, next));
                        clutches[x] = DiffClutch::Free(2.0 * sign * next);
                        solution = s;
                    }
                    if !moved {
                        break;
                    }
                }
            }
            (clutches, solution)
        };

        let held = lsds.map(|l| if l.is_some() { DiffClutch::Held } else { DiffClutch::Free(0.0) });
        let (mut holds, mut clutches) = ([WheelHold::Free; 4], held);
        let mut diffs = diffs_for(holds);
        let mut tries = 0;
        let solution = loop {
            let mut first = solve(clutches, &diffs);
            for _ in 0..CAPACITY_ITERATIONS {
                let next = classify(clutches, &diffs, first.4);
                if next == holds {
                    break;
                }
                holds = next;
                diffs = diffs_for(holds);
                first = solve(clutches, &diffs);
            }
            if lsds.iter().all(Option::is_none) {
                break first;
            }
            let base = if clutches == held { first } else { solve(held, &diffs) };
            let (next, solution) = lsd_clutches(&diffs, base);
            let same = next == clutches;
            clutches = next;
            tries += 1;
            if same || tries == CAPACITY_ITERATIONS || classify(clutches, &diffs, solution.4) == holds {
                break solution;
            }
        };
        let (clutch, tg, input_drag, shaft, axle_torques, axle_omegas, centre) = solution;

        let mut out = DrivetrainOutput {
            gear: self.gear,
            engine_torque,
            indicated_power: indicated * self.omega.max(0.0),
            starter_torque,
            compression_torque: compression.unwrap_or(0.0),
            firing_torque: firing,
            dog_impulse: dogs.impulse,
            dog_energy: dogs.energy,
            dog_bounce: dogs.bounced && !ratchet,
            dog_ratchet: ratchet,
            limiter,
            ignition_cut: cutting,
            grinding,
            cranking,
            ..Default::default()
        };
        self.gear_node_omega = wg + (tg - shaft - drag) / ig * dt;
        let start_omega = self.omega;
        self.omega += (crank_torque - clutch) / ie * dt;
        self.input_omega = if in_gear { g * self.gear_node_omega } else { self.input_omega + (clutch - input_drag) / ii * dt };
        self.last_clutch_torque = clutch;
        let slip = self.omega - self.input_omega;
        self.clutch_stuck = hold > 0.0 && slip.abs() < STUCK_SLIP;
        out.clutch_slip_rpm = slip / RPM_TO_RAD_S;
        out.clutch_power = (clutch * 0.5 * (omega - input_omega + slip)).abs();
        if let Some(th) = &p.clutch.thermal {
            if let Some(lining) = &mut self.clutch_lining {
                *lining = (*lining - th.wear_rate(self.clutch_temperature) * out.clutch_power * dt).max(0.0);
            }
            let air = (th.cooling(self.omega), self.ambient);
            self.clutch_temperature = relax(self.clutch_temperature, th.heat_capacity, out.clutch_power, &[air], dt);
        }
        if in_gear {
            out.loss_power = (clutch * g - tg) * self.gear_node_omega;
        }
        out.loss_power += drag * self.gear_node_omega + input_drag * self.input_omega;

        for x in 0..2 {
            if !d.layout.drives(x) {
                continue;
            }
            let shaft = axle_torques[x];
            let (diff, f, spider) = diffs[x].solve(clutches[x], rate(&diffs[x], clutches[x], shaft), shaft);
            let state = &mut self.axles[x];
            state.input_omega = if d.layout == DriveLayout::All { axle_omegas[x] } else { self.gear_node_omega };
            state.start_rate = diffs[x].rate0;
            state.lsd_torque = 0.5 * f;
            state.lsd_locked = clutches[x] == DiffClutch::Held;
            state.spider_omega = spider;
            out.lsd_torque[x] = state.lsd_torque;
            out.spider_omega[x] = spider;
            let (l, r) = (2 * x, 2 * x + 1);
            out.wheel_torques[l] = 0.5 * shaft + 0.5 * diff;
            out.wheel_torques[r] = 0.5 * shaft - 0.5 * diff;
            let (common, half) = (diffs[x].mean_speed(shaft, diff), diffs[x].half_speed(shaft, diff));
            out.predicted_wheel_omegas[l] = common + half;
            out.predicted_wheel_omegas[r] = common - half;
        }

        out.clutch_torque = clutch;
        out.shaft_torque = shaft;
        out.axle_torques = axle_torques;
        (out.centre_torque, out.centre_locked) = centre;

        let swept = if self.engine == EngineState::Stalled { self.omega * dt } else { 0.5 * (start_omega + self.omega) * dt };
        let tdc = p.engine.compression.as_ref().map(|c| {
            let every = CYCLE / f64::from(c.cylinders);
            let before = (self.crank_angle / every).floor();
            if ((self.crank_angle + swept) / every).floor() > before {
                let share = ((before + 1.0) * every - self.crank_angle) / swept;
                let interval = self.since_tdc + share * dt;
                self.since_tdc = (1.0 - share) * dt;
                Some(every / interval)
            } else {
                self.since_tdc += dt;
                None
            }
        });
        if let Some(c) = &p.engine.compression {
            c.sweep_charges(self.crank_angle, swept, &mut self.charges);
        }
        self.crank_angle = (self.crank_angle + swept).rem_euclid(CYCLE);
        if let Some(c) = &p.engine.compression {
            c.leak(self.crank_angle, dt, &mut self.charges);
        }
        out.crank_angle = self.crank_angle;
        self.sweeps.push(swept, dt);

        let w = self.omega;
        let fire = st.fire_rpm * RPM_TO_RAD_S;
        let (fires, slow) = match tdc {
            Some(interval) => (interval.is_some_and(|mean| mean >= fire), interval.is_some_and(|mean| mean < fire) || w <= 0.0),
            None => (w >= fire, w < fire),
        };
        self.engine = match self.engine {
            EngineState::Running if w < 0.3 * idle => EngineState::Stalled,
            EngineState::Stalled | EngineState::Starting if w > 0.5 * idle => EngineState::Running,
            EngineState::Stalled if cranking && fires => EngineState::Starting,
            EngineState::Starting if !cranking && slow => EngineState::Stalled,
            state => state,
        };
        if !self.fuel {
            self.engine = EngineState::Stalled;
        }
        if let Some(c) = &p.engine.compression
            && self.engine != EngineState::Stalled
        {
            self.charges = c.fresh_charges(self.crank_angle);
        }
        let oil = &p.engine.oil;
        let heat = (oil.heat_share * out.indicated_power).max(friction * self.omega.max(0.0))
            - oil.cooling * (self.oil_temperature - self.ambient);
        if self.oil_temperature < oil.warm || heat < 0.0 {
            self.oil_temperature = (self.oil_temperature + heat * dt / oil.heat_capacity).min(oil.warm);
        }
        out.stalled = self.engine == EngineState::Stalled;
        out.knocked_out = self.knocked_out();
        out.rpm = self.rpm();
        out.mean_rpm = self.mean_rpm(params);
        out.input_rpm = self.input_rpm();
        out.boost = self.turbo.boost;
        out.wastegate = self.turbo.wastegate;
        out
    }

    pub fn integrate_twist(&mut self, params: &DrivetrainParams, wheel_omegas: [f64; 4], dt: f64) {
        apex_core::profile_scope!("drivetrain twist");
        let layout = params.driveline.layout;
        #[allow(clippy::needless_range_loop)]
        for x in 0..2 {
            if !layout.drives(x) {
                continue;
            }
            let (l, r) = (2 * x, 2 * x + 1);
            let ax = params.axle(x);
            let a = &mut self.axles[x];
            let wm = 0.5 * (wheel_omegas[l] + wheel_omegas[r]);
            let rate = a.input_omega - wm;
            let mean_rate = 0.5 * (a.start_rate + rate);
            a.rate = rate;
            let twist_before = a.twist;
            a.twist += mean_rate * dt;
            let mid_twist = 0.5 * (twist_before + a.twist);
            let half_speed = 0.5 * (wheel_omegas[l] - wheel_omegas[r]);
            let before = a.twist_diff;
            let [kl, kr] = ax.stiffness;
            let [cl, cr] = ax.damping;
            let (k, c) = (kl + kr, cl + cr);
            let (dk, dc) = (kl - kr, cl - cr);
            let f = 2.0 * a.lsd_torque;
            a.twist_diff = if a.lsd_locked {
                a.twist_diff - half_speed * dt
            } else if ax.spider_inertia > 0.0 {
                a.twist_diff + (a.spider_omega - half_speed) * dt
            } else if dk == 0.0 && dc == 0.0 {
                (f * dt + c * a.twist_diff) / (k * dt + c)
            } else {
                (f * dt - (dk * mid_twist + dc * mean_rate) * dt + c * a.twist_diff) / (k * dt + c)
            };
            if a.lsd_locked {
                a.spider_omega = 0.0;
            } else if ax.spider_inertia == 0.0 {
                a.spider_omega = (a.twist_diff - before) / dt + half_speed;
            }
        }
    }
}

fn at_capacity<S>(start: f64, most: f64, solve: impl Fn(f64) -> (f64, S)) -> S {
    let tolerance = |c: f64| 1e-9 * (1.0 + c.abs());
    let mut c0 = start.clamp(0.0, most);
    let (cap, mut solution) = solve(c0);
    let mut g0 = cap - c0;
    if g0.abs() <= tolerance(c0) {
        return solution;
    }
    let mut c1 = cap.clamp(0.0, most);
    for _ in 0..CAPACITY_ITERATIONS {
        let (cap, s) = solve(c1);
        solution = s;
        let g1 = cap - c1;
        if g1.abs() <= tolerance(c1) || c1 == c0 {
            break;
        }
        let next = if g1 != g0 { c1 - g1 * (c1 - c0) / (g1 - g0) } else { cap };
        (c0, g0) = (c1, g1);
        c1 = next.clamp(0.0, most);
    }
    solution
}

fn smoothstep(x: f64) -> f64 {
    x * x * (3.0 - 2.0 * x)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::CarParams;

    const CAR: &str = include_str!("../../../data/cars/ff1600_placeholder.toml");

    #[derive(Debug, Clone)]
    struct Drivetrain {
        p: DrivetrainParams,
        s: super::Drivetrain,
    }

    impl std::ops::Deref for Drivetrain {
        type Target = super::Drivetrain;
        fn deref(&self) -> &super::Drivetrain {
            &self.s
        }
    }

    impl std::ops::DerefMut for Drivetrain {
        fn deref_mut(&mut self) -> &mut super::Drivetrain {
            &mut self.s
        }
    }

    #[allow(dead_code)]
    impl Drivetrain {
        fn new(p: DrivetrainParams) -> Self {
            let s = super::Drivetrain::new(&p);
            Self { p, s }
        }
        fn params(&self) -> &DrivetrainParams {
            &self.p
        }
        fn set_oil_temperature(&mut self, t: f64) {
            self.s.set_oil_temperature(&self.p, t);
        }
        fn stop_engine(&mut self) {
            self.s.stop_engine(&self.p);
        }
        fn mean_rpm(&self) -> f64 {
            self.s.mean_rpm(&self.p)
        }
        fn match_speed(&mut self, carrier_omega: f64) {
            self.s.match_speed(&self.p, carrier_omega);
        }
        fn shift_up(&mut self) {
            self.s.shift_up(&self.p);
        }
        fn shift_down(&mut self) {
            self.s.shift_down(&self.p);
        }
        fn set_lever(&mut self, lever: Option<i32>) {
            self.s.set_lever(&self.p, lever);
        }
        fn can_engage(&self, target: i32, clutch_pedal: Option<f64>) -> bool {
            self.s.can_engage(&self.p, target, clutch_pedal)
        }
        fn engage_dogs(&mut self) -> Engagement {
            self.s.engage_dogs(&self.p)
        }
        fn step(&mut self, throttle: f64, clutch_pedal: Option<f64>, wheel_omegas: [f64; 4], load_torques: [f64; 4], wheel_inertias: [f64; 4], dt: f64) -> DrivetrainOutput {
            self.s.step(&self.p, throttle, clutch_pedal, wheel_omegas, load_torques, wheel_inertias, dt)
        }
        fn integrate_twist(&mut self, wheel_omegas: [f64; 4], dt: f64) {
            self.s.integrate_twist(&self.p, wheel_omegas, dt);
        }
    }


    fn params() -> DrivetrainParams {
        let car: crate::CarParams = toml::from_str(CAR).unwrap();
        car.drivetrain()
    }

    fn smooth() -> DrivetrainParams {
        let mut p = params();
        p.engine.compression.as_mut().unwrap().firing_pulses = false;
        p
    }

    struct Rig {
        dt: Drivetrain,
        omegas: [f64; 2],
        inertia: f64,
    }

    impl Rig {
        fn new(params: DrivetrainParams, inertia: f64) -> Self {
            Self { dt: Drivetrain::new(params), omegas: [0.0; 2], inertia }
        }

        fn step(&mut self, throttle: f64, clutch: Option<f64>, loads: [f64; 2], h: f64) -> DrivetrainOutput {
            let [l, r] = self.omegas;
            let out = self.dt.step(throttle, clutch, [0.0, 0.0, l, r], [0.0, 0.0, loads[0], loads[1]], [self.inertia; 4], h);
            for ((omega, torque), load) in self.omegas.iter_mut().zip(&out.wheel_torques[2..]).zip(loads) {
                *omega += (torque - load) / self.inertia * h;
            }
            let [l, r] = self.omegas;
            self.dt.integrate_twist([0.0, 0.0, l, r], h);
            out
        }
    }

    fn frequency(samples: &[f64], h: f64) -> f64 {
        let mean = samples.iter().sum::<f64>() / samples.len() as f64;
        let crossings: Vec<usize> = samples
            .windows(2)
            .enumerate()
            .filter(|(_, w)| (w[0] - mean) <= 0.0 && (w[1] - mean) > 0.0)
            .map(|(i, _)| i)
            .collect();
        if crossings.len() < 2 {
            return 0.0;
        }
        let n = crossings.len() - 1;
        n as f64 / ((crossings[n] - crossings[0]) as f64 * h)
    }

    fn shunt(gear: i32, h: f64) -> (f64, f64, Vec<f64>) {
        shunt_of(smooth(), gear, h)
    }

    fn shunt_of(p: DrivetrainParams, gear: i32, h: f64) -> (f64, f64, Vec<f64>) {
        let mut rig = Rig::new(p.clone(), 1e9);
        let g = p.overall_ratio(gear);
        let w = 3000.0 * RPM_TO_RAD_S / g;
        rig.dt.match_speed(w);
        rig.dt.gear = gear;
        rig.dt.omega = w * g;
        rig.omegas = [w; 2];
        let mut shaft = Vec::new();
        for i in 0..(6.0 / h) as usize {
            let throttle = if i as f64 * h >= 4.0 { 1.0 } else { 0.2 };
            let out = rig.step(throttle, None, [0.0; 2], h);
            if i as f64 * h > 4.0 {
                shaft.push(out.shaft_torque);
            }
        }
        let d = &p.driveline;
        let inertia = (p.engine.inertia + p.gearbox.input_inertia) * g * g + d.inertia;
        let k = p.common_stiffness();
        let c = d.damping.total() * k / d.stiffness.total();
        let wn = (k / inertia).sqrt();
        let zeta = c / (2.0 * (k * inertia).sqrt());
        let expected = wn * (1.0 - zeta * zeta).sqrt() / (2.0 * PI);
        (frequency(&shaft[..(0.8 / h) as usize], h), expected, shaft)
    }

    #[test]
    fn shunt_frequency_matches_the_two_mass_model() {
        for gear in [1, 4] {
            let (f, expected, shaft) = shunt(gear, 1e-3);
            assert!((f / expected - 1.0).abs() < 0.03, "gear {gear}: {f:.2} Hz vs {expected:.2} Hz");
            let last = *shaft.last().unwrap();
            let peak = shaft.iter().copied().fold(f64::MIN, f64::max);
            assert!(peak > 1.2 * last, "gear {gear}: peak {peak:.0} vs settled {last:.0} N m");
        }
        let (f1, ..) = shunt(1, 1e-3);
        assert!((4.0..8.0).contains(&f1), "first gear shunt {f1:.2} Hz");
    }

    fn damping_ratio(trace: &[f64], h: f64) -> f64 {
        let tail = (0.3 / h) as usize;
        let settled = trace[trace.len() - tail..].iter().sum::<f64>() / tail as f64;
        let x: Vec<f64> = trace.iter().map(|s| s - settled).collect();
        let peaks: Vec<f64> =
            (1..x.len() - 1).filter(|&i| x[i] > x[i - 1] && x[i] >= x[i + 1] && x[i] > 0.0).map(|i| x[i]).take(4).collect();
        let n = peaks.len() - 1;
        let delta = (peaks[0] / peaks[n]).pln() / n as f64;
        delta / (4.0 * PI * PI + delta * delta).sqrt()
    }

    #[test]
    fn shunt_is_step_size_independent() {
        let p = smooth();
        for gear in [1, 4] {
            let (fast, _, fast_trace) = shunt(gear, 1e-3);
            let (slow, _, slow_trace) = shunt(gear, 1.0 / 360.0);
            assert!((fast / slow - 1.0).abs() < 0.03, "gear {gear}: {fast:.2} vs {slow:.2} Hz");
            let (zf, zs) = (damping_ratio(&fast_trace, 1e-3), damping_ratio(&slow_trace, 1.0 / 360.0));
            let g = p.overall_ratio(gear);
            let d = &p.driveline;
            let inertia = (p.engine.inertia + p.gearbox.input_inertia) * g * g + d.inertia;
            let own = d.damping.total() / (2.0 * (d.stiffness.total() * inertia).sqrt());
            assert!((zs / zf - 1.0).abs() < 0.1, "gear {gear}: damping ratio {zf:.4} at 1 kHz vs {zs:.4} at 360 Hz");
            assert!(zf > 0.0 && zf.max(zs) < own, "gear {gear}: damping ratio {zf:.4} / {zs:.4} vs the shafts' own {own:.4}");
        }
    }

    #[test]
    fn steady_drive_loses_the_mesh_efficiency_and_drag() {
        let p = smooth();
        let mut rig = Rig::new(p.clone(), 1e9);
        let g = p.overall_ratio(2);
        let w = 4000.0 * RPM_TO_RAD_S / g;
        rig.dt.match_speed(w);
        rig.dt.gear = 2;
        rig.dt.omega = w * g;
        rig.omegas = [w; 2];
        let mut out = DrivetrainOutput::default();
        for _ in 0..8000 {
            out = rig.step(0.6, None, [0.0; 2], 1e-3);
        }
        let d = &p.driveline;
        let drag = d.drag[0] + d.drag[1] * w;
        let expected = out.clutch_torque * g * d.efficiency - drag;
        assert!(out.clutch_slip_rpm.abs() < 1.0, "slip {}", out.clutch_slip_rpm);
        assert!((out.shaft_torque / expected - 1.0).abs() < 1e-3, "{} vs {expected}", out.shaft_torque);
        let input = out.clutch_torque * w * g;
        let delivered = out.shaft_torque * w;
        assert!((out.loss_power - (input - delivered)).abs() < 1e-3 * input, "loss {} vs {}", out.loss_power, input - delivered);
        assert!((delivered / input - 0.94).abs() < 0.02, "efficiency {}", delivered / input);
    }

    #[test]
    fn overrun_loses_power_the_other_way() {
        let p = smooth();
        let mut rig = Rig::new(p.clone(), 1e9);
        let g = p.overall_ratio(3);
        let w = 5000.0 * RPM_TO_RAD_S / g;
        rig.dt.match_speed(w);
        rig.dt.gear = 3;
        rig.dt.omega = w * g;
        rig.omegas = [w; 2];
        let mut out = DrivetrainOutput::default();
        for _ in 0..8000 {
            out = rig.step(0.0, None, [0.0; 2], 1e-3);
        }
        let d = &p.driveline;
        let drag = d.drag[0] + d.drag[1] * w;
        assert!(out.clutch_torque < 0.0);
        let expected = out.clutch_torque * g / d.efficiency - drag;
        assert!((out.shaft_torque / expected - 1.0).abs() < 1e-3, "{} vs {expected}", out.shaft_torque);
    }

    #[test]
    fn reverse_drives_the_wheels_backwards() {
        let p = params();
        let mut rig = Rig::new(p.clone(), 5.0);
        rig.dt.set_lever(Some(REVERSE));
        let mut out = DrivetrainOutput::default();
        for _ in 0..2000 {
            out = rig.step(0.3, None, [0.0; 2], 1e-3);
        }
        assert_eq!(out.gear, REVERSE);
        assert!(rig.omegas[0] < -5.0, "wheels at {} rad/s", rig.omegas[0]);
        assert!(out.wheel_torques[2] < 0.0);
    }

    #[test]
    fn sequential_goes_through_neutral_to_reverse_only_when_stopped() {
        let p = params();
        let mut rig = Rig::new(p.clone(), 5.0);
        let settle = |rig: &mut Rig| {
            for _ in 0..200 {
                rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
            }
        };
        rig.dt.shift_down();
        settle(&mut rig);
        assert_eq!(rig.dt.gear(), NEUTRAL);
        rig.dt.shift_down();
        settle(&mut rig);
        assert_eq!(rig.dt.gear(), REVERSE);
        rig.dt.shift_down();
        settle(&mut rig);
        assert_eq!(rig.dt.gear(), REVERSE, "nothing below reverse");
        rig.dt.shift_up();
        settle(&mut rig);
        rig.dt.shift_up();
        settle(&mut rig);
        assert_eq!(rig.dt.gear(), 1);

        let mut rolling = Rig::new(p, 1e9);
        rolling.dt.match_speed(20.0);
        rolling.omegas = [20.0; 2];
        rolling.dt.shift_down();
        for _ in 0..200 {
            rolling.step(0.0, None, [0.0; 2], 1e-3);
        }
        assert_eq!(rolling.dt.gear(), 1);
    }

    fn in_third() -> Rig {
        let p = params();
        let mut rig = Rig::new(p.clone(), 1e9);
        let w = 4500.0 * RPM_TO_RAD_S / p.overall_ratio(3);
        rig.dt.match_speed(w);
        rig.omegas = [w; 2];
        rig.dt.set_lever(Some(3));
        rig
    }

    #[test]
    fn h_pattern_dogs_grind_without_clutch_or_matched_revs() {
        let mut rig = in_third();
        rig.dt.set_lever(Some(2));
        let out = rig.step(0.0, Some(0.0), [0.0; 2], 1e-3);
        assert!(out.grinding && out.gear == NEUTRAL, "{out:?}");

        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        assert!(!out.grinding && out.gear == 2, "{out:?}");
        let mut slip_seen: f64 = 0.0;
        for i in 0..2000 {
            let pedal = (1.0 - f64::from(i) / 300.0).max(0.0);
            let out = rig.step(0.3, Some(pedal), [0.0; 2], 1e-3);
            slip_seen = slip_seen.max(out.clutch_slip_rpm.abs());
        }
        let out = rig.step(0.3, Some(0.0), [0.0; 2], 1e-3);
        assert!(slip_seen > 1000.0, "slip seen {slip_seen}");
        assert!(out.clutch_slip_rpm.abs() < 1.0, "locked again: {}", out.clutch_slip_rpm);
        let expected = rig.omegas[0] * rig.dt.params().overall_ratio(2) / RPM_TO_RAD_S;
        assert!((out.rpm - expected).abs() < 50.0, "{} rpm (mean {}) vs {expected}", out.rpm, out.mean_rpm);
    }

    #[test]
    fn h_pattern_clutchless_shift_with_matched_revs_goes_in() {
        let mut rig = in_third();
        rig.dt.set_lever(Some(NEUTRAL));
        let target = rig.omegas[0] * rig.dt.params().overall_ratio(2) / RPM_TO_RAD_S;
        let mut out = rig.step(1.0, Some(0.0), [0.0; 2], 1e-3);
        while out.rpm < target - 100.0 {
            out = rig.step(1.0, Some(0.0), [0.0; 2], 1e-3);
        }
        rig.dt.set_lever(Some(2));
        let out = rig.step(0.0, Some(0.0), [0.0; 2], 1e-3);
        assert!(out.gear == 2 && !out.grinding, "{out:?}");
    }

    #[test]
    fn h_pattern_reverse_only_goes_in_nearly_stopped() {
        let mut rig = in_third();
        rig.dt.set_lever(Some(REVERSE));
        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        assert!(out.grinding && out.gear == NEUTRAL, "{out:?}");
        let mut rig = Rig::new(params(), 5.0);
        rig.dt.set_lever(Some(REVERSE));
        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        assert!(!out.grinding && out.gear == REVERSE, "{out:?}");
    }

    fn stalled_in_first() -> (Rig, Vec<f64>) {
        let mut rig = Rig::new(params(), 1e9);
        rig.dt.set_lever(Some(1));
        let mut shaft = Vec::new();
        let mut stalled_at = None;
        for i in 0..4000 {
            let out = rig.step(0.0, Some(0.0), [0.0; 2], 1e-3);
            if out.stalled && stalled_at.is_none() {
                stalled_at = Some(i);
            }
            if stalled_at.is_some() {
                assert!(out.stalled && !out.cranking, "restarted on its own at step {i}: {out:?}");
                shaft.push(out.shaft_torque.abs());
            }
        }
        assert!(stalled_at.is_some_and(|s| s < 500), "never stalled");
        (rig, shaft)
    }

    #[test]
    fn braked_wheels_hold_the_shafts_wind_up() {
        for h in [1e-3, 1.0 / 360.0] {
            let p = params();
            let k = p.driveline.stiffness.total();
            let (inertia, brake, road) = (0.5, 1500.0, -240.0);
            let mut d = Drivetrain::new(p);
            d.set_lever(Some(2));
            d.stop_engine();
            d.axles[1].twist = 0.006;
            let wound = k * d.axles[1].twist;
            let mut omegas = [0.0; 2];
            let mut worst: f64 = 0.0;
            for i in 0..(3.0 / h) as usize {
                d.set_wheel_friction([0.0, 0.0, brake, brake]);
                let out = d.step(0.0, Some(0.0), [0.0, 0.0, omegas[0], omegas[1]], [0.0, 0.0, road, road], [inertia; 4], h);
                if i == 0 {
                    assert!((out.shaft_torque - wound).abs() < 0.05 * wound, "h {h}: shaft {} vs wound {wound}", out.shaft_torque);
                }
                worst = worst.max(out.shaft_torque.abs());
                for (omega, torque) in omegas.iter_mut().zip(&out.wheel_torques[2..]) {
                    let free = *omega + (torque - road) * h / inertia;
                    let reach = brake * h / inertia;
                    *omega = if free.abs() <= reach { 0.0 } else { free - reach * free.signum() };
                }
                d.integrate_twist([0.0, 0.0, omegas[0], omegas[1]], h);
            }
            assert_eq!(omegas, [0.0; 2], "h {h}: the brakes let go");
            assert!(worst <= 1.001 * wound, "h {h}: shaft reached {worst} from {wound}");
        }
    }

    fn split_mu_stop(lsd: LsdParams, mu: [f64; 2], brakes: [f64; 2], h: f64) -> (f64, [f64; 2]) {
        let mut p = params();
        p.lsd = Some(lsd);
        let (inertia, radius, load, mass) = (0.6, 0.28, 1500.0, 560.0);
        let mut d = Drivetrain::new(p);
        d.set_lever(Some(2));
        let mut v: f64 = 15.0;
        let mut omegas = [v / radius; 2];
        d.match_speed(v / radius);
        let mut worst: f64 = 0.0;
        for _ in 0..(4.0 / h) as usize {
            let road = [0, 1].map(|j| {
                let slip = (omegas[j] * radius - v) / v.max(1.0);
                mu[j] * load * (slip / 0.1).clamp(-1.0, 1.0) * radius
            });
            d.set_wheel_friction([0.0, 0.0, brakes[0], brakes[1]]);
            let out = d.step(0.0, Some(0.0), [0.0, 0.0, omegas[0], omegas[1]], [0.0, 0.0, road[0], road[1]], [inertia; 4], h);
            for j in 0..2 {
                let free = omegas[j] + (out.wheel_torques[2 + j] - road[j]) * h / inertia;
                let reach = brakes[j] * h / inertia;
                omegas[j] = if free.abs() <= reach { 0.0 } else { free - reach * free.signum() };
                worst = worst.max((out.predicted_wheel_omegas[2 + j] - omegas[j]).abs());
            }
            d.integrate_twist([0.0, 0.0, omegas[0], omegas[1]], h);
            let force = -(road[0] + road[1]) / radius - 0.8 * mass * 9.81 * v.signum() * (v.abs() > 0.05) as u8 as f64;
            v = (v + force / mass * h).max(0.0);
        }
        (worst, omegas)
    }

    #[test]
    fn split_mu_stop_with_an_lsd_predicts_each_wheel_under_its_brake() {
        let lsd = LsdParams { preload: 40.0, power_ramp: 0.3, coast_ramp: 0.2 };
        for h in [1e-3, 1.0 / 360.0] {
            for (mu, brakes) in [([1.0, 0.3], [600.0, 600.0]), ([1.0, 1.0], [900.0, 200.0]), ([1.0, 0.2], [500.0, 900.0])] {
                let (worst, end) = split_mu_stop(lsd.clone(), mu, brakes, h);
                println!("h {h:.5}, mu {mu:?}, brakes {brakes:?}: worst prediction error {worst:.2e} rad/s, wheels end at {end:?}");
                assert!(worst < 1e-6 && end == [0.0; 2], "h {h}, mu {mu:?}, brakes {brakes:?}: {worst} rad/s, {end:?}");
            }
        }
    }

    fn restart(rig: &mut Rig, pedal: f64) -> (usize, usize, usize) {
        let idle = rig.dt.params().engine.idle_rpm;
        let (mut cranked, mut fired) = (None, None);
        for i in 0..3000 {
            let out = rig.step(0.0, Some(pedal), [0.0; 2], 1e-3);
            if out.cranking && cranked.is_none() {
                cranked = Some(i);
                assert!((out.starter_torque - rig.dt.params().engine.starter.torque).abs() < 1.0, "{out:?}");
            }
            if !out.stalled && fired.is_none() {
                fired = Some(i);
            }
            if (out.rpm / idle - 1.0).abs() < 0.04 && !out.cranking {
                return (cranked.unwrap(), fired.unwrap(), i);
            }
        }
        panic!("no restart: {} rpm, stalled {}", rig.dt.rpm(), rig.dt.stalled());
    }

    #[test]
    fn stalls_against_held_wheels_and_restarts_on_the_starter_with_the_clutch_pressed() {
        let (mut rig, shaft) = stalled_in_first();
        let peak = |s: &[f64]| s.iter().copied().fold(0.0, f64::max);
        let (early, late) = (peak(&shaft[..500]), peak(&shaft[shaft.len() - 500..]));
        assert!(late < 0.3 * early, "not decaying: {early:.0} then {late:.0} N m");
        let (cranked, fired, idling) = restart(&mut rig, 1.0);
        assert_eq!(cranked, 0, "auto-start cranks at once");
        assert!((5..250).contains(&fired), "fired after {fired} ms");
        assert!((150..1000).contains(&idling), "idling after {idling} ms");
    }

    #[test]
    fn without_auto_start_only_the_starter_button_restarts() {
        let (mut rig, _) = stalled_in_first();
        rig.dt.set_auto_start(false);
        for _ in 0..1000 {
            let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
            assert!(out.stalled && !out.cranking && out.rpm.abs() < 1.0, "{out:?}");
        }
        let idle = rig.dt.params().engine.idle_rpm;
        let mut steps = 0;
        while rig.dt.stalled() || rig.dt.rpm() < 0.5 * idle {
            rig.dt.set_starter(true);
            let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
            assert!(out.cranking);
            steps += 1;
            assert!(steps < 1000, "never caught");
        }
        rig.dt.set_starter(false);
        for _ in 0..1000 {
            rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        }
        assert!((rig.dt.rpm() / idle - 1.0).abs() < 0.04, "{} rpm", rig.dt.rpm());
        let (mut rig, _) = stalled_in_first();
        rig.dt.set_auto_start(false);
        rig.dt.set_starter(true);
        rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        rig.dt.set_starter(false);
        for _ in 0..2000 {
            rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        }
        assert!(rig.dt.stalled() && rig.dt.rpm() < 1.0, "{} rpm", rig.dt.rpm());
    }

    #[test]
    fn starved_engine_dies_and_starts_only_with_fuel() {
        let mut rig = Rig::new(params(), 1e9);
        rig.dt.set_lever(Some(NEUTRAL));
        rig.step(0.0, None, [0.0; 2], 1e-3);
        rig.dt.set_fuel_supply(false);
        let out = rig.step(1.0, None, [0.0; 2], 1e-3);
        assert!(out.stalled && out.indicated_power == 0.0 && out.engine_torque < 0.0, "{out:?}");
        for _ in 0..2000 {
            let out = rig.step(1.0, None, [0.0; 2], 1e-3);
            assert!(out.stalled && !out.cranking, "{out:?}");
        }
        rig.dt.set_starter(true);
        for _ in 0..2000 {
            let out = rig.step(1.0, None, [0.0; 2], 1e-3);
            assert!(out.stalled && out.cranking && out.indicated_power == 0.0, "{out:?}");
        }
        rig.dt.set_starter(false);
        let mut pushed = Rig::new(params(), 1e9);
        pushed.omegas = [60.0; 2];
        pushed.dt.match_speed(60.0);
        pushed.dt.set_fuel_supply(false);
        for _ in 0..500 {
            let out = pushed.step(1.0, None, [0.0; 2], 1e-3);
            assert!(out.stalled && out.rpm > 2000.0, "{out:?}");
        }
        rig.dt.set_fuel_supply(true);
        let idle = rig.dt.params().engine.idle_rpm;
        for _ in 0..1500 {
            rig.step(0.0, None, [0.0; 2], 1e-3);
        }
        assert!(!rig.dt.stalled() && (rig.dt.mean_rpm() / idle - 1.0).abs() < 0.04, "{} rpm", rig.dt.mean_rpm());
    }

    #[test]
    fn starter_cranking_speed_follows_the_motor_line() {
        let p = params();
        let st = p.engine.starter.clone();
        let mut rig = Rig::new(p, 1e9);
        rig.dt.set_lever(Some(NEUTRAL));
        rig.dt.engine = EngineState::Stalled;
        rig.dt.omega = 0.5 * st.free_rpm * RPM_TO_RAD_S;
        rig.dt.set_starter(true);
        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        assert!((out.starter_torque - 0.5 * st.torque).abs() < 1e-9, "{out:?}");
        rig.dt.omega = 1.2 * st.free_rpm * RPM_TO_RAD_S;
        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        assert_eq!(out.starter_torque, 0.0, "overrunning clutch");
    }

    #[test]
    fn starter_in_gear_with_the_clutch_engaged_turns_the_wheels() {
        let (mut rig, _) = stalled_in_first();
        rig.inertia = 0.5 * 560.0 * 0.28 * 0.28;
        rig.omegas = [0.0; 2];
        rig.dt.set_auto_start(false);
        rig.dt.set_starter(true);
        let mut shaft = Vec::new();
        let mut out = DrivetrainOutput::default();
        while shaft.len() < 1000 {
            out = rig.step(0.0, Some(0.0), [0.0; 2], 1e-3);
            assert!(out.cranking, "{out:?}");
            if !out.stalled {
                break;
            }
            shaft.push(out.shaft_torque);
        }
        let mean = shaft.iter().sum::<f64>() / shaft.len() as f64;
        let peak = shaft.iter().copied().fold(f64::MIN, f64::max);
        assert!(shaft.len() > 100 && mean > 100.0 && peak > 1.5 * mean, "{} ms, mean {mean:.0}, peak {peak:.0} N m", shaft.len());
        assert!(!out.stalled && out.rpm >= rig.dt.params().engine.starter.fire_rpm, "{out:?}");
        assert!(rig.omegas[0] > 0.1, "wheels at {} rad/s", rig.omegas[0]);
    }

    #[test]
    fn clutch_pedal_launch_slips_then_locks() {
        let p = params();
        let mut rig = Rig::new(p.clone(), 0.5 * 560.0 * 0.28 * 0.28);
        rig.dt.set_lever(Some(1));
        let mut out = DrivetrainOutput::default();
        for i in 0..4000 {
            let t = f64::from(i) * 1e-3;
            let pedal = if t < 0.5 { 1.0 } else { (1.0 - (t - 0.5) / 2.5).max(0.0) };
            let throttle = if t < 0.5 { 0.3 } else { 0.6 };
            out = rig.step(throttle, Some(pedal), [0.0; 2], 1e-3);
            assert!(!out.stalled && out.rpm > 700.0, "bogged to {} rpm at {t:.2} s", out.rpm);
        }
        assert!(out.clutch_slip_rpm.abs() < 1.0, "slip {}", out.clutch_slip_rpm);
        assert!(rig.omegas[0] > 5.0, "moving at {} rad/s", rig.omegas[0]);
    }

    const CAR_INERTIA: f64 = 0.5 * 560.0 * 0.28 * 0.28;

    fn launch(rig: &mut Rig) -> (f64, f64) {
        rig.dt.set_lever(Some(1));
        let (h, mut slipped) = (1e-3, 0.0);
        for i in 0..4000 {
            let t = f64::from(i) * h;
            let pedal = if t < 0.5 { 1.0 } else { (1.0 - (t - 0.5) / 2.5).max(0.0) };
            let out = rig.step(if t < 0.5 { 0.3 } else { 0.6 }, Some(pedal), [0.0; 2], h);
            slipped += out.clutch_power * h;
        }
        let speed = rig.omegas[0];
        rig.dt.set_lever(Some(0));
        while rig.omegas[0].abs() > 1e-3 {
            let brake = rig.omegas.map(|w| 300.0 * (w / 0.05).ptanh());
            let out = rig.step(0.0, Some(1.0), brake, h);
            slipped += out.clutch_power * h;
        }
        (slipped, speed)
    }

    #[test]
    fn a_launch_heats_the_clutch_by_the_energy_it_slips() {
        let mut p = params();
        p.clutch.thermal.as_mut().unwrap().cooling = [0.0, 0.0];
        let c = p.clutch.thermal.as_ref().unwrap().heat_capacity;
        let mut rig = Rig::new(p, CAR_INERTIA);
        let before = rig.dt.s.clutch_temperature();
        let (slipped, speed) = launch(&mut rig);
        let rise = rig.dt.s.clutch_temperature() - before;
        assert!((rise - slipped / c).abs() < 1e-9 * rise, "{rise} K against {slipped} J / {c} J/K");
        let at_lock_up = 2.0 * 0.5 * CAR_INERTIA * speed * speed;
        assert!(slipped > 0.8 * at_lock_up && slipped < 2.5 * at_lock_up, "{slipped} J slipped, {at_lock_up} J in the car");
    }

    #[test]
    fn launches_in_a_row_heat_the_clutch_and_it_cools_between() {
        let mut rig = Rig::new(params(), CAR_INERTIA);
        let air = rig.dt.s.ambient_temperature();
        let mut temperatures = vec![rig.dt.s.clutch_temperature()];
        for _ in 0..5 {
            launch(&mut rig);
            temperatures.push(rig.dt.s.clutch_temperature());
        }
        let rises: Vec<f64> = temperatures.windows(2).map(|w| w[1] - w[0]).collect();
        assert!(rises.iter().all(|&r| (10.0..40.0).contains(&r)), "{rises:?} K a launch");
        let hot = rig.dt.s.clutch_temperature();
        for _ in 0..120_000 {
            rig.step(0.0, Some(1.0), rig.omegas.map(|w| 300.0 * (w / 0.05).ptanh()), 1e-3);
        }
        let cooled = rig.dt.s.clutch_temperature();
        assert!(cooled < hot - 0.2 * (hot - air) && cooled > air, "{hot} K -> {cooled} K in two minutes at idle");
    }

    #[test]
    fn a_hot_clutch_slips_at_less_torque() {
        let p = params();
        let mut rig = Rig::new(p.clone(), 1e9);
        rig.dt.set_lever(Some(1));
        let pedal = p.clutch.pedal_travel[1] - 0.35 * (p.clutch.pedal_travel[1] - p.clutch.pedal_travel[0]);
        let full = p.clutch.max_torque * p.pedal_engagement(pedal);
        for _ in 0..1000 {
            rig.step(1.0, Some(1.0), [0.0; 2], 1e-3);
        }
        let mut least = f64::INFINITY;
        for _ in 0..30_000 {
            let (t, lining) = (rig.dt.s.clutch_temperature(), rig.dt.s.clutch_lining());
            let out = rig.step(1.0, Some(pedal), [0.0; 2], 1e-3);
            assert!(out.clutch_slip_rpm.abs() > 1000.0, "{out:?}");
            let expected = p.clutch.capacity(t, lining) * p.pedal_engagement(pedal);
            assert!((out.clutch_torque.abs() - expected).abs() < 1e-6 * full, "{} N m at {t} K, expected {expected}", out.clutch_torque);
            least = least.min(out.clutch_torque.abs());
        }
        let hot = rig.dt.s.clutch_temperature() - ZERO_CELSIUS;
        assert!(hot > 350.0, "ridden for 30 s: {hot} degC");
        assert!(least < 0.8 * full, "slips at {least} N m, {full} N m cold");
    }

    fn cool_wear_rate(p: &DrivetrainParams) -> f64 {
        p.clutch.thermal.as_ref().unwrap().wear_rate(ZERO_CELSIUS + 20.0)
    }

    #[test]
    fn a_launch_wears_the_lining_by_the_energy_it_slips() {
        let p = params();
        let rate = cool_wear_rate(&p);
        let mut rig = Rig::new(p.clone(), CAR_INERTIA);
        let new = rig.dt.s.clutch_lining().unwrap();
        assert_eq!(new, 1.5e-3);
        let (slipped, _) = launch(&mut rig);
        let worn = new - rig.dt.s.clutch_lining().unwrap();
        assert!(rig.dt.s.clutch_temperature() < ZERO_CELSIUS + 200.0, "on the curve's flat part");
        assert!((worn - rate * slipped).abs() < 1e-9 * worn, "{worn} m worn against {slipped} J at {rate} m/J");
        let launches = new / worn;
        assert!((1000.0..20_000.0).contains(&launches), "a cool clutch lasts {launches:.0} launches");
    }

    #[test]
    fn a_cooked_clutch_wears_many_times_faster() {
        let p = params();
        let mut rig = Rig::new(p.clone(), 1e9);
        rig.dt.set_lever(Some(1));
        let pedal = p.clutch.pedal_travel[1] - 0.35 * (p.clutch.pedal_travel[1] - p.clutch.pedal_travel[0]);
        for _ in 0..1000 {
            rig.step(1.0, Some(1.0), [0.0; 2], 1e-3);
        }
        let second = |rig: &mut Rig| {
            let (before, mut slipped) = (rig.dt.s.clutch_lining().unwrap(), 0.0);
            for _ in 0..1000 {
                slipped += rig.step(1.0, Some(pedal), [0.0; 2], 1e-3).clutch_power * 1e-3;
            }
            (before - rig.dt.s.clutch_lining().unwrap()) / slipped
        };
        let cool = cool_wear_rate(&p);
        let first = second(&mut rig);
        assert!((first - cool).abs() < 0.05 * cool, "first second {first} m/J, cool {cool}");
        let mut seconds = 1;
        while rig.dt.s.clutch_temperature() < ZERO_CELSIUS + 350.0 && seconds < 60 {
            second(&mut rig);
            seconds += 1;
        }
        let hot = second(&mut rig);
        assert!(hot > 10.0 * cool, "past 350 degC after {seconds} s: {hot} m/J against {cool}");
        for _ in 0..60 {
            second(&mut rig);
        }
        assert_eq!(rig.dt.s.clutch_lining(), Some(0.0), "ridden for a minute more: worn to the rivets");
    }

    #[test]
    fn wear_moves_the_clamp_load_up_then_down() {
        let p = params();
        let pedal = 0.5 * (p.clutch.pedal_travel[0] + p.clutch.pedal_travel[1]);
        let torque_at = |worn_mm: f64| {
            let mut rig = Rig::new(p.clone(), 1e9);
            rig.dt.set_lever(Some(1));
            for _ in 0..500 {
                rig.step(1.0, Some(1.0), [0.0; 2], 1e-3);
            }
            rig.dt.s.set_clutch_lining(Some((1.5 - worn_mm) * 1e-3));
            rig.step(1.0, Some(pedal), [0.0; 2], 1e-3).clutch_torque.abs()
        };
        let new = torque_at(0.0);
        let ratios = [0.5, 1.0, 1.5].map(|w| torque_at(w) / new);
        let close = |a: f64, b: f64| (a - b).abs() < 1e-3;
        assert!(close(ratios[0], 1.07) && close(ratios[1], 1.04) && close(ratios[2], 0.88), "{ratios:?}");
        assert!(close(torque_at(3.0) / new, 0.88), "worn through: the clamp at the rivets");
    }

    #[test]
    fn a_lining_cannot_wear_below_nothing_and_a_car_without_wear_has_none() {
        let mut p = params();
        let mut rig = Rig::new(p.clone(), 1e9);
        rig.dt.s.set_clutch_lining(Some(-1.0));
        assert_eq!(rig.dt.s.clutch_lining(), Some(0.0));
        let t = p.clutch.thermal.as_mut().unwrap();
        t.lining_mm = None;
        t.wear_mm_per_mj_by_temperature_c = None;
        t.clamp_by_wear_mm = None;
        let mut rig = Rig::new(p.clone(), 1e9);
        rig.dt.s.set_clutch_lining(Some(1e-3));
        assert_eq!(rig.dt.s.clutch_lining(), None);
        assert_eq!(p.clutch.capacity(ZERO_CELSIUS + 20.0, None), p.clutch.max_torque);
    }

    #[test]
    fn clutch_wear_needs_its_thickness_and_its_rate_together() {
        let with = |edit: fn(&mut ClutchThermalParams)| {
            let mut p = params();
            edit(p.clutch.thermal.as_mut().unwrap());
            p.clutch.validate()
        };
        assert_eq!(with(|_| ()), Ok(()));
        assert!(with(|t| t.lining_mm = None).is_err());
        assert!(with(|t| t.wear_mm_per_mj_by_temperature_c = None).is_err());
        assert!(with(|t| {
            t.lining_mm = None;
            t.wear_mm_per_mj_by_temperature_c = None;
        })
        .is_err(), "a clamp curve without wear");
        assert_eq!(with(|t| t.clamp_by_wear_mm = None), Ok(()), "wear with a constant clamp");
        assert!(with(|t| t.clamp_by_wear_mm = Some(vec![[0.5, 1.0], [0.2, 1.1]])).is_err());
        assert!(with(|t| t.lining_mm = Some(0.0)).is_err());
    }

    #[test]
    fn a_clutch_without_a_thermal_model_never_fades() {
        let mut p = params();
        p.clutch.thermal = None;
        let mut rig = Rig::new(p.clone(), 1e9);
        rig.dt.set_lever(Some(1));
        rig.dt.s.set_clutch_temperature(ZERO_CELSIUS + 600.0);
        let out = rig.step(1.0, Some(0.5), [0.0; 2], 1e-3);
        assert!((out.clutch_torque.abs() - p.clutch.max_torque * p.pedal_engagement(0.5)).abs() < 1e-9, "{out:?}");
        assert_eq!(rig.dt.s.clutch_temperature(), ZERO_CELSIUS + 600.0);
    }

    fn one_level() -> DrivetrainParams {
        let mut p = smooth();
        p.clutch.thermal = None;
        p.clutch.friction = None;
        p
    }

    fn with_friction(static_ratio: f64, sliding: &[[f64; 2]]) -> DrivetrainParams {
        let mut p = smooth();
        p.clutch.thermal = None;
        p.clutch.friction = Some(ClutchFrictionParams { static_ratio, sliding_by_slip_rpm: sliding.to_vec() });
        p
    }

    struct SlowLaunch {
        shaft: Vec<f64>,
        slip_rpm: Vec<f64>,
        expected_hz: f64,
    }

    fn slow_launch(mut p: DrivetrainParams, h: f64) -> SlowLaunch {
        p.engine.inertia = 20.0;
        let g = p.overall_ratio(1);
        let mut rig = Rig::new(p.clone(), CAR_INERTIA);
        let w = 1000.0 * RPM_TO_RAD_S / g;
        rig.dt.match_speed(w);
        rig.dt.gear = 1;
        rig.dt.omega = 1500.0 * RPM_TO_RAD_S;
        rig.omegas = [w; 2];
        let [engaged, free] = p.clutch.pedal_travel;
        let pedal = free - 0.3 * (free - engaged);
        let plateau = p.clutch.friction_ratio(false, 1000.0);
        let passed = p.clutch.max_torque * 0.3 * plateau * g * p.driveline.efficiency;
        let closing = 200.0 * RPM_TO_RAD_S / g;
        let load = 0.5 * (passed - 2.0 * CAR_INERTIA * closing);
        let (mut shaft, mut slip_rpm) = (Vec::new(), Vec::new());
        for _ in 0..(4.0 / h) as usize {
            let out = rig.step(0.75, Some(pedal), [load; 2], h);
            shaft.push(out.shaft_torque);
            slip_rpm.push(out.clutch_slip_rpm);
        }
        let node = p.driveline.inertia + g * g * p.gearbox.input_inertia;
        let k = p.common_stiffness();
        let expected_hz = (k * (1.0 / node + 1.0 / (2.0 * CAR_INERTIA))).sqrt() / (2.0 * PI);
        SlowLaunch { shaft, slip_rpm, expected_hz }
    }

    fn judder_window(r: &SlowLaunch, h: f64) -> (f64, f64) {
        let settled = (0.5 / h) as usize;
        let entry = settled + r.slip_rpm[settled..].iter().position(|s| s.abs() < 300.0).unwrap();
        let w = &r.shaft[entry..entry + (0.3 / h) as usize];
        let mean = w.iter().sum::<f64>() / w.len() as f64;
        let rms = (w.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / w.len() as f64).sqrt();
        (rms, frequency(w, h))
    }

    #[test]
    fn a_falling_sliding_friction_judders_at_the_clutch_side_mode_and_a_flat_one_does_not() {
        let flat = with_friction(1.2, &[[0.0, 1.0]]);
        let falling = with_friction(1.2, &[[0.0, 1.0], [300.0, 0.7]]);
        let mut hz = Vec::new();
        for h in [1e-3, 1.0 / 360.0] {
            let r = slow_launch(falling.clone(), h);
            let (rms, f) = judder_window(&r, h);
            assert!(rms > 50.0, "h {h}: judder {rms:.1} N m rms");
            assert!((f / r.expected_hz - 1.0).abs() < 0.1, "h {h}: {f:.2} Hz against the clutch-side mode's {:.2} Hz", r.expected_hz);
            hz.push(f);
            for p in [&flat, &one_level()] {
                let r = slow_launch(p.clone(), h);
                let (rms, _) = judder_window(&r, h);
                assert!(rms < 1.0, "h {h}: a flat curve slides smoothly, {rms:.2} N m rms");
                assert!(r.slip_rpm.last().unwrap().abs() < 1.0, "and locks");
            }
        }
        assert!((hz[0] / hz[1] - 1.0).abs() < 0.05, "{hz:?} Hz at 1 kHz and 360 Hz");
    }

    struct BreakAway {
        held: f64,
        sliding: Vec<f64>,
        resticks: usize,
        at: f64,
        clamp: f64,
    }

    fn break_away(p: DrivetrainParams, h: f64) -> BreakAway {
        let mut q = p.clone();
        q.engine.inertia = 20.0;
        let g = q.overall_ratio(1);
        let mut rig = Rig::new(q.clone(), CAR_INERTIA);
        let w = 1000.0 * RPM_TO_RAD_S / g;
        rig.dt.match_speed(w);
        rig.dt.gear = 1;
        rig.dt.omega = 1000.0 * RPM_TO_RAD_S;
        rig.omegas = [w; 2];
        let [engaged, free] = q.clutch.pedal_travel;
        let pedal = free - 0.3 * (free - engaged);
        let (mut held, mut sliding, mut resticks, mut broke, mut was_slipping, mut at) = (0.0_f64, Vec::new(), 0, false, false, 0.0);
        for i in 0..(3.0 / h) as usize {
            let load = 400.0 * i as f64 * h;
            let out = rig.step(0.0, Some(pedal), [load; 2], h);
            let slipping = out.clutch_slip_rpm.abs() > 0.01;
            if !broke && !slipping {
                held = held.max(out.clutch_torque.abs());
            }
            if broke && was_slipping && slipping {
                sliding.push(out.clutch_torque.abs());
            }
            if broke && was_slipping && !slipping {
                resticks += 1;
            }
            if !broke && slipping {
                at = i as f64 * h;
            }
            broke |= slipping;
            was_slipping = slipping;
        }
        BreakAway { held, sliding, resticks, at, clamp: q.clutch.max_torque * 0.3 }
    }

    #[test]
    fn a_stuck_clutch_holds_to_its_sticking_capacity_then_slides_at_the_sliding_one() {
        let mut runs = Vec::new();
        for h in [1e-3, 1.0 / 360.0] {
            let r = break_away(with_friction(1.2, &[[0.0, 1.0]]), h);
            let (held, clamp) = (r.held, r.clamp);
            assert!(held > 1.19 * clamp && held <= 1.2 * clamp + 1e-9, "h {h}: held {held:.2} N m, sliding {clamp:.2}, sticking {:.2}", 1.2 * clamp);
            assert!(r.sliding.len() > 100 && r.sliding.iter().all(|t| (t - clamp).abs() < 1e-9), "h {h}: slides at {:?}", r.sliding);
            let one = break_away(one_level(), h);
            assert!(one.held <= one.clamp + 1e-9 && one.held > 0.99 * one.clamp, "h {h}: one level, held {:.2} of {:.2}", one.held, one.clamp);
            assert!(one.sliding.iter().all(|t| (t - one.clamp).abs() < 1e-9) && one.resticks == 0, "h {h}: one level slides without sticking again");
            assert!(r.at > one.at, "h {h}: sticking holds longer, {} s against {} s", r.at, one.at);
            runs.push(r);
        }
        assert!((runs[0].at - runs[1].at).abs() < 2.0 / 360.0, "breaks away at {} s and {} s", runs[0].at, runs[1].at);
        assert!(runs[0].resticks.abs_diff(runs[1].resticks) <= 1, "stick-slip cycles {} and {}", runs[0].resticks, runs[1].resticks);
    }

    #[test]
    fn pedal_bite_range() {
        let p = params();
        assert_eq!(p.pedal_engagement(0.0), 1.0);
        assert_eq!(p.pedal_engagement(p.clutch.pedal_travel[0]), 1.0);
        assert_eq!(p.pedal_engagement(p.clutch.pedal_travel[1]), 0.0);
        assert_eq!(p.pedal_engagement(1.0), 0.0);
        let mid = 0.5 * (p.clutch.pedal_travel[0] + p.clutch.pedal_travel[1]);
        assert!((p.pedal_engagement(mid) - 0.5).abs() < 1e-12);
    }

    fn one_wheel_off(lsd: Option<LsdParams>) -> (DrivetrainOutput, [f64; 2]) {
        let mut p = params();
        p.lsd = lsd;
        p.driveline.spider_inertia = 0.0;
        let mut rig = Rig::new(p, 0.6);
        let mut out = DrivetrainOutput::default();
        for _ in 0..300 {
            let road = 200.0 * rig.omegas[1];
            out = rig.step(0.5, None, [0.0, road], 1e-3);
        }
        (out, rig.omegas)
    }

    #[test]
    fn open_diff_spins_the_unloaded_wheel() {
        let (out, w) = one_wheel_off(None);
        assert_eq!(out.lsd_torque[1], 0.0);
        assert_eq!(out.wheel_torques[2], out.wheel_torques[3]);
        assert!(w[0] > 10.0 * w[1].abs().max(0.1), "left {} vs right {}", w[0], w[1]);
    }

    #[test]
    fn lsd_moves_torque_to_the_gripping_wheel_up_to_its_capacity() {
        let lsd = LsdParams { preload: 40.0, power_ramp: 0.3, coast_ramp: 0.2 };
        let (out, _) = one_wheel_off(Some(lsd.clone()));
        let capacity = lsd.preload + lsd.power_ramp * out.shaft_torque.abs();
        assert!(out.shaft_torque > 0.0);
        assert!((out.lsd_torque[1] + capacity).abs() < 1e-9, "{} vs {capacity}", out.lsd_torque[1]);
        assert!(out.wheel_torques[3] - out.wheel_torques[2] > 0.99 * 2.0 * capacity);
        let mut p = params();
        p.lsd = Some(LsdParams { preload: 1000.0, ..lsd });
        let ks = 0.5 * p.driveline.stiffness.total();
        let mut rig = Rig::new(p, 0.6);
        let mut out = DrivetrainOutput::default();
        for _ in 0..3000 {
            out = rig.step(0.5, None, [0.0, 50.0], 1e-3);
        }
        assert!((rig.omegas[0] - rig.omegas[1]).abs() < 1e-3, "{:?}", rig.omegas);
        assert!((out.lsd_torque[1] + 25.0).abs() < 0.1, "transfer {}", out.lsd_torque[1]);
        let [.., l, r] = rig.dt.twists();
        assert!(((l - r) * ks - 2.0 * out.lsd_torque[1]).abs() < 0.5, "twists {l} {r}: {} N m", (l - r) * ks);
    }

    #[test]
    fn open_diff_winds_both_half_shafts_alike() {
        let mut p = params();
        p.driveline.spider_inertia = 0.0;
        let mut rig = Rig::new(p, 0.6);
        for _ in 0..300 {
            let road = 200.0 * rig.omegas[1];
            let out = rig.step(0.5, None, [0.0, road], 1e-3);
            assert_eq!(out.wheel_torques[2], out.wheel_torques[3]);
            let [.., l, r] = rig.dt.twists();
            assert_eq!(l, r);
            assert_eq!(l, rig.dt.twist(1));
        }
        assert!(rig.dt.twist(1) > 0.0);
    }

    #[test]
    fn locked_lsd_winds_the_half_shafts_up_in_a_turn_until_it_slips() {
        let mut p = params();
        let lsd = LsdParams { preload: 150.0, power_ramp: 0.0, coast_ramp: 0.0 };
        p.lsd = Some(lsd.clone());
        let ks = 0.5 * p.driveline.stiffness.total();
        for h in [1e-3, 1.0 / 360.0] {
            let mut rig = Rig::new(p.clone(), 1e9);
            rig.dt.set_lever(Some(NEUTRAL));
            rig.omegas = [30.0, 30.3];
            rig.dt.gear_node_omega = 30.15;
            let mut first_slip = None;
            let mut out = DrivetrainOutput::default();
            for i in 0..(1.0 / h) as usize {
                out = rig.step(0.0, None, [0.0; 2], h);
                assert!(out.lsd_torque[1] >= -1e-9, "{out:?}");
                if out.lsd_torque[1] >= lsd.preload - 1e-9 && first_slip.is_none() {
                    first_slip = Some(i as f64 * h);
                }
            }
            let expected = 2.0 * lsd.preload / (ks * 0.3);
            let t = first_slip.expect("never slipped");
            assert!((t / expected - 1.0).abs() < 0.05, "h {h}: slipped at {t:.4} s vs {expected:.4}");
            assert!((out.lsd_torque[1] - lsd.preload).abs() < 1e-9);
            let [.., l, r] = rig.dt.twists();
            assert!(l > 0.0 && r < 0.0, "opposite wind-up: {l} {r}");
            assert!((ks * (l - r) / 2.0 - lsd.preload).abs() < 1.0, "h {h}: {} N m", ks * (l - r) / 2.0);
        }
    }

    #[test]
    fn dogs_exchange_momentum_with_the_input_shaft() {
        let mut rig = in_third();
        let p = rig.dt.params().clone();
        let (ig, ii, g2) = (p.driveline.inertia, p.gearbox.input_inertia, p.overall_ratio(2));
        rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        let (wg, wi) = (rig.dt.gear_node_omega, rig.dt.input_omega);
        rig.dt.set_lever(Some(2));
        let expected = (ig * wg + g2 * ii * wi) / (ig + g2 * g2 * ii);
        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        assert_eq!(out.gear, 2);
        assert!((out.dog_impulse - ig * (expected - wg)).abs() < 1e-9, "{} vs {}", out.dog_impulse, ig * (expected - wg));
        assert!(out.dog_impulse < -0.5, "{out:?}");
        assert!((out.input_rpm - g2 * rig.dt.gear_node_omega / RPM_TO_RAD_S).abs() < 1e-9);
    }

    fn crunch(input_rpm: Option<f64>, h: f64) -> (f64, f64) {
        let mut rig = in_third();
        rig.step(0.0, Some(1.0), [0.0; 2], h);
        let matched = rig.dt.params().overall_ratio(2) * rig.dt.gear_node_omega;
        rig.dt.input_omega = input_rpm.map_or(matched, |r| r * RPM_TO_RAD_S);
        rig.dt.set_lever(Some(2));
        let mut peak: f64 = 0.0;
        let mut impulse = 0.0;
        for _ in 0..(0.3 / h) as usize {
            let out = rig.step(0.0, Some(1.0), [0.0; 2], h);
            impulse += out.dog_impulse;
            peak = peak.max(out.shaft_torque.abs());
        }
        (peak, impulse)
    }

    #[test]
    fn unmatched_dog_engagement_kicks_the_driveline() {
        let (quiet, none) = crunch(None, 1e-3);
        let (kick, impulse) = crunch(Some(4500.0), 1e-3);
        assert!(none.abs() < 1e-9 && quiet < 10.0, "matched: {quiet} N m, {none} N m s");
        assert!(kick > 500.0 && impulse < -0.5, "{kick:.0} N m, {impulse:.2} N m s");
        let (coarse, coarse_impulse) = crunch(Some(4500.0), 1.0 / 360.0);
        assert!((coarse / kick - 1.0).abs() < 0.2, "{coarse:.0} vs {kick:.0} N m");
        assert!((coarse_impulse / impulse - 1.0).abs() < 1e-3, "{coarse_impulse} vs {impulse} N m s");
    }

    #[test]
    fn free_input_shaft_keeps_its_speed_with_the_clutch_pressed() {
        let mut rig = in_third();
        rig.dt.set_lever(Some(NEUTRAL));
        let p = rig.dt.params().clone();
        let [da, db] = p.gearbox.input_drag;
        let w0 = rig.dt.input_omega;
        let mut out = DrivetrainOutput::default();
        for _ in 0..200 {
            out = rig.step(1.0, Some(1.0), [0.0; 2], 1e-3);
        }
        assert!(out.rpm > 6000.0, "blip {}", out.rpm);
        let tau = p.gearbox.input_inertia / db;
        let expected = (w0 + da / db) * (-0.2 / tau).pexp() - da / db;
        let wi = out.input_rpm * RPM_TO_RAD_S;
        assert!((wi / expected - 1.0).abs() < 2e-3, "{wi} vs {expected}");
        for _ in 0..200 {
            out = rig.step(0.2, Some(0.0), [0.0; 2], 1e-3);
        }
        assert!(out.clutch_slip_rpm.abs() < 1.0, "{out:?}");
    }

    struct Rig4 {
        dt: Drivetrain,
        omegas: [f64; 4],
        inertia: [f64; 4],
    }

    impl Rig4 {
        fn new(params: DrivetrainParams, inertia: f64) -> Self {
            Self { dt: Drivetrain::new(params), omegas: [0.0; 4], inertia: [inertia; 4] }
        }

        fn step(&mut self, throttle: f64, clutch: Option<f64>, loads: [f64; 4], h: f64) -> DrivetrainOutput {
            let out = self.dt.step(throttle, clutch, self.omegas, loads, self.inertia, h);
            for (i, load) in loads.iter().enumerate() {
                self.omegas[i] += (out.wheel_torques[i] - load) / self.inertia[i] * h;
            }
            self.dt.integrate_twist(self.omegas, h);
            out
        }
    }

    fn awd(centre: CentreDiffParams) -> DrivetrainParams {
        let mut p = smooth();
        p.driveline.layout = DriveLayout::All;
        p.centre_diff = Some(centre);
        p
    }

    #[test]
    fn layouts_drive_their_own_wheels() {
        assert_eq!(DriveLayout::default(), DriveLayout::Rear);
        assert_eq!(DriveLayout::Rear.driven(), [false, false, true, true]);
        assert_eq!(DriveLayout::Front.driven(), [true, true, false, false]);
        assert_eq!(DriveLayout::All.driven(), [true; 4]);
        for l in [DriveLayout::Rear, DriveLayout::Front, DriveLayout::All] {
            let from_corners: Vec<usize> = (0..4).filter(|&i| l.driven()[i]).collect();
            assert_eq!(l.corners(), &from_corners[..]);
        }
        let mut p = params();
        p.driveline.layout = DriveLayout::Front;
        p.lsd = Some(LsdParams { preload: 40.0, power_ramp: 0.3, coast_ramp: 0.2 });
        let mut rig = Rig4::new(p, 0.6);
        let mut out = DrivetrainOutput::default();
        for _ in 0..300 {
            let road = 200.0 * rig.omegas[1];
            out = rig.step(0.5, None, [0.0, road, 0.0, 0.0], 1e-3);
            assert_eq!(&out.wheel_torques[2..], &[0.0, 0.0]);
        }
        assert!(rig.omegas[0] > 1.0 && rig.omegas[2] == 0.0, "{:?}", rig.omegas);
        assert!(out.lsd_torque[0] < -1.0 && out.lsd_torque[1] == 0.0, "{:?}", out.lsd_torque);
        assert_eq!(out.axle_torques, [out.shaft_torque, 0.0]);
    }

    #[test]
    fn car_file_checks_the_layout_tables() {
        let p = params();
        let mut awd_without_centre = p.clone();
        awd_without_centre.driveline.layout = DriveLayout::All;
        assert!(awd_without_centre.validate().unwrap_err().contains("centre_diff"));
        let mut centre_on_rwd = p.clone();
        centre_on_rwd.centre_diff = Some(CentreDiffParams::open(0.5));
        assert!(centre_on_rwd.validate().is_err());
        let mut front_lsd_on_fwd = p.clone();
        front_lsd_on_fwd.driveline.layout = DriveLayout::Front;
        front_lsd_on_fwd.front_lsd = Some(LsdParams { preload: 1.0, power_ramp: 0.0, coast_ramp: 0.0 });
        assert!(front_lsd_on_fwd.validate().is_err());
        assert!(awd(CentreDiffParams::open(1.2)).validate().is_err());
        assert!(awd(CentreDiffParams::open(0.4)).validate().is_ok());
        let car = CAR.replace("[driveline]", "[driveline]\nlayout = \"all\"") + "\n[centre_diff]\nfront_share = 0.4\npreload = 50.0\n";
        let parsed: CarParams = toml::from_str(&car).unwrap();
        assert_eq!(parsed.driveline.layout, DriveLayout::All);
        assert_eq!(parsed.centre_diff.as_ref().map(|c| (c.front_share, c.preload, c.viscous)), Some((0.4, 50.0, 0.0)));
        assert!(toml::from_str::<CarParams>(&(car + "split = 1.0\n")).is_err());
    }

    #[test]
    fn open_centre_diff_splits_torque_as_set() {
        let share = 0.35;
        let centre = CentreDiffParams { front_stiffness: Some(PerShaft::Both(7000.0)), ..CentreDiffParams::open(share) };
        for h in [1e-3, 1.0 / 360.0] {
            let p = awd(centre.clone());
            let w = 4000.0 * RPM_TO_RAD_S / p.overall_ratio(2);
            let mut rig = Rig4::new(p, 1e9);
            rig.dt.match_speed(w);
            rig.omegas = [w; 4];
            let mut out = DrivetrainOutput::default();
            for _ in 0..(3.0 / h) as usize {
                out = rig.step(0.6, None, [0.0; 4], h);
                let [f, r] = out.axle_torques;
                assert!((f - share * out.shaft_torque).abs() < 1e-9 * out.shaft_torque.abs().max(1.0), "{out:?}");
                assert!((f + r - out.shaft_torque).abs() < 1e-9 * out.shaft_torque.abs().max(1.0));
                assert_eq!(out.centre_torque, 0.0);
            }
            assert!(out.shaft_torque > 300.0 && out.clutch_slip_rpm.abs() < 1.0, "{out:?}");
            assert_eq!(out.wheel_torques[0], 0.5 * out.axle_torques[0]);
        }
        let mut rig = Rig4::new(awd(CentreDiffParams::open(share)), 0.6);
        let mut out = DrivetrainOutput::default();
        for _ in 0..300 {
            let road = 400.0 * rig.omegas[2];
            out = rig.step(0.5, None, [0.0, 0.0, road, road], 1e-3);
        }
        let [f, r] = out.axle_torques;
        assert!((r / f - (1.0 - share) / share).abs() < 1e-6, "{f} {r}");
        assert!(rig.omegas[0] > 5.0 * rig.omegas[2].abs().max(0.1), "{:?}", rig.omegas);
    }

    #[test]
    fn locked_centre_keeps_the_axles_together() {
        for h in [1e-3, 1.0 / 360.0] {
            let mut rig = Rig4::new(awd(CentreDiffParams { locked: true, ..CentreDiffParams::open(0.5) }), 0.6);
            let mut out = DrivetrainOutput::default();
            for _ in 0..(3.0 / h) as usize {
                let (wf, wr) = (rig.omegas[0], rig.omegas[2]);
                out = rig.step(0.4, None, [2.0 * wf, 2.0 * wf, 15.0 * wr, 15.0 * wr], h);
                assert!(out.centre_locked);
            }
            let w = rig.omegas;
            assert!(w[0] > 5.0 && (w[0] - w[2]).abs() < 1e-3 * w[0], "h {h}: {w:?}");
            assert!(out.centre_torque < -0.2 * out.shaft_torque, "h {h}: {out:?}");
            let [f, r] = out.axle_torques;
            assert!((r / f - 7.5).abs() < 0.05 * 7.5, "h {h}: {f} {r}");
        }
    }

    #[test]
    fn centre_clutch_winds_up_then_slips_at_its_capacity_without_chatter() {
        let centre = CentreDiffParams { preload: 150.0, ..CentreDiffParams::open(0.5) };
        let p = awd(centre);
        let (k, c) = (p.driveline.stiffness.total(), p.driveline.damping.total());
        let dw = 0.3;
        let expected = (2.0 * 150.0 / dw - c) / k;
        for h in [1e-3, 1.0 / 360.0] {
            let mut rig = Rig4::new(p.clone(), 1e9);
            rig.dt.set_lever(Some(NEUTRAL));
            rig.omegas = [30.0, 30.0, 30.0 + dw, 30.0 + dw];
            rig.dt.gear_node_omega = 30.0 + 0.5 * dw;
            let mut first_slip = None;
            let mut last = 0.0;
            for i in 0..(1.0 / h) as usize {
                let out = rig.step(0.0, None, [0.0; 4], h);
                let x = out.centre_torque;
                assert!((-1e-9..=150.0 + 1e-9).contains(&x), "h {h}: {out:?}");
                match first_slip {
                    None if !out.centre_locked => first_slip = Some(i as f64 * h),
                    None => assert!(x >= last - 1e-9, "h {h}: transfer fell while held"),
                    Some(_) => assert!(!out.centre_locked && (x - 150.0).abs() < 1e-9, "h {h} step {i}: {out:?}"),
                }
                last = x;
            }
            let t = first_slip.expect("never slipped");
            assert!((t / expected - 1.0).abs() < 0.05, "h {h}: slipped at {t:.4} s vs {expected:.4}");
        }
    }

    #[test]
    fn awd_shunt_rings_on_both_axles_springs() {
        let stiff = |c: CentreDiffParams| CentreDiffParams { front_stiffness: Some(PerShaft::Both(7000.0)), front_ratio: 0.96, ..c };
        let held = stiff(CentreDiffParams { preload: 5000.0, ..CentreDiffParams::open(0.4) });
        let open = stiff(CentreDiffParams::open(0.2));
        for (centre, name) in [(held, "held"), (open, "open")] {
            let p = awd(centre);
            let rear = p.common_stiffness();
            for gear in [1, 4] {
                let mut rig = Rig4::new(p.clone(), 1e9);
                let g = p.overall_ratio(gear);
                let w = 3000.0 * RPM_TO_RAD_S / g;
                rig.dt.match_speed(w);
                rig.dt.gear = gear;
                rig.dt.omega = w * g;
                rig.omegas = [w / 0.96, w / 0.96, w, w];
                let h = 1e-3;
                let mut shaft = Vec::new();
                for i in 0..(6.0 / h) as usize {
                    let throttle = if i as f64 * h >= 4.0 { 1.0 } else { 0.2 };
                    let out = rig.step(throttle, None, [0.0; 4], h);
                    if i as f64 * h > 4.0 {
                        shaft.push(out.shaft_torque);
                    }
                }
                let f = frequency(&shaft[..(0.8 / h) as usize], h);
                let inertia = (p.engine.inertia + p.gearbox.input_inertia) * g * g + p.driveline.inertia;
                let model = |k: f64| (k / inertia).sqrt() / (2.0 * PI);
                let (expected, one_axle) = (model(p.shunt_stiffness()), model(rear));
                assert!((f / expected - 1.0).abs() < 0.04, "{name} gear {gear}: {f:.2} Hz vs {expected:.2} Hz (rear alone {one_axle:.2})");
            }
        }
    }

    fn split_mu_centre(p: &DrivetrainParams, h: f64) -> (f64, usize) {
        let cd = p.centre_diff.clone().unwrap();
        let mut rig = Rig4::new(p.clone(), 0.6);
        rig.dt.set_lever(Some(1));
        let (mut worst, mut slipping): (f64, usize) = (0.0, 0);
        for _ in 0..(1.5 / h) as usize {
            let w = rig.omegas;
            let out = rig.step(1.0, None, [5.0 * w[0], 5.0 * w[1], 150.0 * w[2], 150.0 * w[3]], h);
            if !out.centre_locked {
                let capacity = cd.capacity(out.shaft_torque);
                worst = worst.max((out.centre_torque.abs() / capacity - 1.0).abs());
                slipping += 1;
            }
        }
        (worst, slipping)
    }

    #[test]
    fn centre_clutch_slips_at_its_capacity_for_its_own_input_torque() {
        let p = awd(CentreDiffParams { preload: 50.0, power_ramp: 0.3, coast_ramp: 0.1, ..CentreDiffParams::open(0.4) });
        for h in [1e-3, 1.0 / 360.0] {
            let (worst, slipping) = split_mu_centre(&p, h);
            assert!(slipping > 100, "h {h}: slipped only {slipping} steps");
            assert!(worst < 1e-6, "h {h}: transfer {:.3} % off its capacity", worst * 100.0);
        }
    }

    #[test]
    fn viscous_coupling_drives_the_front_by_the_speed_difference() {
        let centre = CentreDiffParams { viscous: 50.0, ..CentreDiffParams::open(0.0) };
        for h in [1e-3, 1.0 / 360.0] {
            let mut rig = Rig4::new(awd(centre.clone()), 1e9);
            rig.dt.set_lever(Some(NEUTRAL));
            rig.omegas = [30.0, 30.0, 31.0, 31.0];
            rig.dt.gear_node_omega = 31.0;
            let mut out = DrivetrainOutput::default();
            let mut prev: Option<f64> = None;
            for _ in 0..(1.0 / h) as usize {
                out = rig.step(0.0, None, [0.0; 4], h);
                if let Some(p) = prev {
                    assert!(out.centre_torque >= p - 1e-6, "h {h}: not monotonic {p} -> {}", out.centre_torque);
                }
                prev = Some(out.centre_torque);
            }
            assert!((out.centre_torque / 50.0 - 1.0).abs() < 0.02, "h {h}: {out:?}");
            assert!((out.axle_torques[0] - out.centre_torque).abs() < 1e-9 && !out.centre_locked);
        }
    }

    #[test]
    fn front_ratio_matches_axles_on_different_tires() {
        let wind_up = |front_ratio: f64| {
            let centre = CentreDiffParams { locked: true, front_ratio, ..CentreDiffParams::open(0.5) };
            let mut rig = Rig4::new(awd(centre), 1e9);
            rig.dt.set_lever(Some(NEUTRAL));
            rig.omegas = [30.0 / 0.96, 30.0 / 0.96, 30.0, 30.0];
            rig.dt.gear_node_omega = 30.0;
            let mut out = DrivetrainOutput::default();
            for _ in 0..500 {
                out = rig.step(0.0, None, [0.0; 4], 1e-3);
            }
            out.centre_torque
        };
        let (matched, unmatched) = (wind_up(0.96), wind_up(1.0));
        assert!(matched.abs() < 1.0, "matched: {matched} N m");
        assert!(unmatched < -500.0, "unmatched: {unmatched} N m");
    }

    fn plain() -> DrivetrainParams {
        let mut p = params();
        p.driveline.spider_inertia = 0.0;
        p.engine.compression = None;
        p.gearbox.dog_bounce_energy = None;
        p
    }

    fn trace(p: DrivetrainParams, h: f64) -> Vec<u64> {
        let mut rig = Rig4::new(p, 0.6);
        rig.dt.set_lever(Some(1));
        let mut bits = Vec::new();
        for i in 0..(4.0 / h) as usize {
            let t = i as f64 * h;
            rig.dt.set_lever(Some(if t < 2.0 { 1 } else { 2 }));
            let pedal = if (0.3..0.8).contains(&t) { 1.0 - (t - 0.3) / 0.5 } else if (2.0..2.2).contains(&t) || t < 0.3 { 1.0 } else { 0.0 };
            let w = rig.omegas;
            let out = rig.step(if t < 3.5 { 0.6 } else { 0.0 }, Some(pedal), [20.0 * w[0], 20.0 * w[1], 0.5 * w[2], 60.0 * w[3]], h);
            bits.extend(out.wheel_torques.iter().chain(&rig.dt.twists()).chain(&[out.rpm, out.shaft_torque]).map(|x| x.to_bits()));
        }
        bits
    }

    #[test]
    fn equal_halves_given_each_match_both_together_bit_for_bit() {
        let mut base = plain();
        base.lsd = Some(LsdParams { preload: 40.0, power_ramp: 0.3, coast_ramp: 0.2 });
        let (k, c) = (base.driveline.stiffness.total(), base.driveline.damping.total());
        for layout in [DriveLayout::Rear, DriveLayout::Front, DriveLayout::All] {
            let mut p = base.clone();
            p.driveline.layout = layout;
            if layout == DriveLayout::All {
                p.centre_diff = Some(CentreDiffParams { preload: 50.0, ..CentreDiffParams::open(0.4) });
            }
            let mut each = p.clone();
            each.driveline.stiffness = PerShaft::Each([0.5 * k; 2]);
            each.driveline.damping = PerShaft::Each([0.5 * c; 2]);
            let mut sized = p.clone();
            sized.driveline.shaft_lengths = Some([0.55; 2]);
            sized.driveline.shaft_diameters = Some([0.03; 2]);
            for h in [1e-3, 1.0 / 360.0] {
                let reference = trace(p.clone(), h);
                assert!(reference == trace(each.clone(), h), "{layout:?}: [k/2, k/2] differs");
                assert!(reference == trace(sized.clone(), h), "{layout:?}: equal lengths differ");
            }
        }
    }

    #[test]
    fn shaft_lengths_and_diameters_split_the_stiffness() {
        let mut p = plain();
        p.driveline.shaft_lengths = Some([0.4, 0.7]);
        let [.., l, r] = p.shaft_stiffness();
        assert!((l / r - 1.75).abs() < 1e-12 && (l + r - 12000.0).abs() < 1e-9, "{l} {r}");
        p.driveline.shaft_diameters = Some([0.025, 0.03]);
        let [.., l, r] = p.shaft_stiffness();
        let expected = (0.025f64.powi(4) / 0.4) / (0.03f64.powi(4) / 0.7);
        assert!((l / r - expected).abs() < 1e-12, "{l} {r}");
        let ax = p.axle(1);
        assert!((ax.damping[0] / ax.damping[1] - expected).abs() < 1e-12);
        p.driveline.shaft_lengths = None;
        p.driveline.shaft_diameters = None;
        p.driveline.stiffness = PerShaft::Each([8000.0, 2000.0]);
        assert_eq!(p.axle(1).damping, [16.0, 4.0]);
        assert!((p.common_stiffness() - 4.0 * 8000.0 * 2000.0 / 10000.0).abs() < 1e-9);
    }

    #[test]
    fn unequal_shafts_through_an_open_diff_take_equal_torques_and_wind_up_in_series() {
        for layout in [DriveLayout::Rear, DriveLayout::Front] {
            let mut p = plain();
            p.driveline.layout = layout;
            p.driveline.shaft_lengths = Some([0.4, 0.7]);
            let x = if layout == DriveLayout::Front { 0 } else { 2 };
            for h in [1e-3, 1.0 / 360.0] {
                if layout == DriveLayout::Rear {
                    let (f, expected, _) = shunt_of(p.clone(), 1, h);
                    assert!((f / expected - 1.0).abs() < 0.03, "h {h}: {f:.2} Hz vs {expected:.2} Hz");
                }
                let g = p.overall_ratio(2);
                let w = 4000.0 * RPM_TO_RAD_S / g;
                let mut rig = Rig4::new(p.clone(), 1e9);
                rig.dt.match_speed(w);
                rig.omegas = [w; 4];
                for _ in 0..(6.0 / h) as usize {
                    let out = rig.step(0.6, None, [0.0; 4], h);
                    assert_eq!(out.wheel_torques[x], out.wheel_torques[x + 1]);
                }
                let tw = rig.dt.twists();
                assert!(tw[x] > 0.01 && (tw[x + 1] / tw[x] - 1.75).abs() < 1e-5, "{layout:?} h {h}: {tw:?}");
            }
        }
        let (equal, ..) = shunt_of(plain(), 1, 1e-3);
        let mut p = plain();
        p.driveline.shaft_lengths = Some([0.4, 0.7]);
        let (unequal, ..) = shunt_of(p, 1, 1e-3);
        assert!(unequal < 0.98 * equal, "{unequal:.2} vs {equal:.2} Hz");
    }

    #[test]
    fn a_held_lsd_with_unequal_shafts_splits_a_step_by_their_stiffness() {
        let mut p = plain();
        p.driveline.shaft_lengths = Some([0.4, 0.7]);
        p.lsd = Some(LsdParams { preload: 1000.0, power_ramp: 0.0, coast_ramp: 0.0 });
        for h in [1e-3, 1.0 / 360.0] {
            let g = p.overall_ratio(2);
            let w = 4000.0 * RPM_TO_RAD_S / g;
            let mut rig = Rig4::new(p.clone(), 1e9);
            rig.dt.match_speed(w);
            rig.omegas = [w; 4];
            let mut out = DrivetrainOutput::default();
            for _ in 0..(3.0 / h) as usize {
                out = rig.step(0.6, None, [0.0; 4], h);
            }
            let [.., l, r] = out.wheel_torques;
            assert!(out.shaft_torque > 300.0 && (l / r - 1.75).abs() < 1e-3, "h {h}: {l:.3} / {r:.3}");
            assert!((out.lsd_torque[1] - 0.5 * (l - r)).abs() < 1e-9 && (l + r - out.shaft_torque).abs() < 1e-9);
            let [.., tl, tr] = rig.dt.twists();
            assert!((tl - tr).abs() < 1e-4 * tl, "{tl} {tr}");
        }
        let mut p = plain();
        p.driveline.layout = DriveLayout::All;
        p.front_lsd = Some(LsdParams { preload: 1000.0, power_ramp: 0.0, coast_ramp: 0.0 });
        p.centre_diff = Some(CentreDiffParams { locked: true, front_shaft_lengths: Some([0.7, 0.4]), ..CentreDiffParams::open(0.4) });
        for h in [1e-3, 1.0 / 360.0] {
            let w = 4000.0 * RPM_TO_RAD_S / p.overall_ratio(2);
            let mut rig = Rig4::new(p.clone(), 1e9);
            rig.dt.match_speed(w);
            rig.omegas = [w; 4];
            let mut out = DrivetrainOutput::default();
            for _ in 0..(3.0 / h) as usize {
                out = rig.step(0.6, None, [0.0; 4], h);
            }
            let [fl, fr, rl, rr] = out.wheel_torques;
            assert!(fl > 50.0 && (fr / fl - 1.75).abs() < 1e-3 && rl == rr, "h {h}: {:?}", out.wheel_torques);
        }
    }

    #[test]
    fn an_lsd_on_unequal_shafts_slips_at_its_capacity_without_chatter() {
        let lsd = LsdParams { preload: 40.0, power_ramp: 0.3, coast_ramp: 0.2 };
        let mut p = plain();
        p.lsd = Some(lsd.clone());
        p.driveline.shaft_lengths = Some([0.4, 0.7]);
        for h in [1e-3, 1.0 / 360.0] {
            let mut rig = Rig::new(p.clone(), 0.6);
            let mut slipping = false;
            let mut worst: f64 = 0.0;
            for i in 0..(0.3 / h) as usize {
                let road = 200.0 * rig.omegas[1];
                let out = rig.step(0.5, None, [0.0, road], h);
                let capacity = lsd.preload + lsd.power_ramp * out.shaft_torque.abs();
                if slipping {
                    assert!(!rig.dt.axles[1].lsd_locked, "h {h} step {i}: held again");
                    worst = worst.max((out.lsd_torque[1].abs() / capacity - 1.0).abs());
                }
                slipping |= !rig.dt.axles[1].lsd_locked;
            }
            assert!(worst < 1e-6, "h {h}: transfer {:.3} % off its capacity", worst * 100.0);
            assert!(slipping && rig.omegas[0] > 2.0 * rig.omegas[1], "h {h}: {:?}", rig.omegas);
        }
    }

    #[test]
    fn spider_gears_take_the_torque_that_spins_them() {
        let massless = one_wheel_off(None).1;
        for (jd, h) in [(0.05, 1e-3), (0.05, 1.0 / 360.0), (1e-7, 1e-3)] {
            let mut p = params();
            p.lsd = None;
            p.driveline.spider_inertia = jd;
            let mut rig = Rig::new(p, 0.6);
            for _ in 0..300 {
                let before = rig.dt.spider_omegas()[1];
                let road = 200.0 * rig.omegas[1];
                let out = rig.step(0.5, None, [0.0, road], h);
                let d = out.wheel_torques[2] - out.wheel_torques[3];
                let after = rig.dt.spider_omegas()[1];
                assert!((jd * (after - before) / h + d).abs() < 1e-6 * out.shaft_torque.abs().max(1.0), "jd {jd} h {h}: {d}");
                assert_eq!(after, out.spider_omega[1]);
            }
            if jd < 1e-6 {
                assert!((rig.omegas[0] / massless[0] - 1.0).abs() < 1e-4, "{:?} vs {massless:?}", rig.omegas);
            } else {
                assert!(rig.omegas[0] > 10.0 && rig.dt.spider_omegas()[1] > 5.0, "{:?}", rig.omegas);
            }
        }
    }

    #[test]
    fn compression_torque_is_the_gas_work_and_costs_its_loss_a_cycle() {
        let c = params().engine.compression.unwrap();
        let n = 7200;
        let angles = (0..n).map(|i| i as f64 * CYCLE / n as f64);
        let (lo, hi) = angles.clone().map(|a| c.torque(a)).fold((f64::MAX, f64::MIN), |(lo, hi), t| (lo.min(t), hi.max(t)));
        assert!((-95.0..-85.0).contains(&lo) && (55.0..70.0).contains(&hi), "{lo:.1} .. {hi:.1} N m");
        for a in angles.step_by(97) {
            let numeric = (c.work(a + 1e-6) - c.work(a - 1e-6)) / 2e-6;
            assert!((numeric - c.torque(a)).abs() < 1e-3, "at {a:.3}: {numeric} vs {}", c.torque(a));
        }
        for k in 0..8 {
            assert!(c.torque(f64::from(k) * PI).abs() < 1e-9, "{}", c.torque(f64::from(k) * PI));
        }
        for a in [0.0, 0.7, 5.0] {
            let cycle = c.work(a + CYCLE) - c.work(a);
            assert!((cycle - 4.0 * c.cycle_work()).abs() < 1e-9, "{cycle}");
        }
        assert!((-35.0..-25.0).contains(&c.cycle_work()), "{}", c.cycle_work());
        assert!((17e5..18e5).contains(&c.peak_pressure()), "{} Pa", c.peak_pressure());
        for (a, sweep) in [(1.0, 0.03), (0.4 * PI, 2.9), (1.0, -0.03), (3.0, 7.0)] {
            let mut charges = c.fresh_charges(a);
            let mean = c.gas_torque(a, sweep, &charges);
            let exact = (c.work(a + sweep) - c.work(a)) / sweep;
            assert!((mean / exact - 1.0).abs() < 1e-9, "{a} {sweep}: {mean} vs {exact}");
            c.sweep_charges(a, sweep, &mut charges);
            if sweep > 0.0 {
                let fresh = c.fresh_charges(a + sweep);
                assert!(charges.iter().zip(fresh).all(|(x, y)| (x.a - y.a).abs() < 1e-12 && (x.b - y.b).abs() < 1e-12), "{charges:?} vs {fresh:?}");
            }
        }
        for a in [0.3, 1.0, 2.5, 7.0] {
            assert!(c.gas_torque(a, 0.0, &c.leaked_charges(a)).abs() < 1e-9);
        }
    }

    fn crank(p: DrivetrainParams, fuel: bool, seconds: f64, h: f64) -> (Vec<f64>, Option<(f64, f64, f64)>) {
        crank_with(Drivetrain::new(p), fuel, seconds, h)
    }

    fn crank_with(mut d: Drivetrain, fuel: bool, seconds: f64, h: f64) -> (Vec<f64>, Option<(f64, f64, f64)>) {
        d.set_lever(Some(NEUTRAL));
        d.set_auto_start(false);
        d.set_fuel_supply(fuel);
        d.crank_angle = 0.4 * PI;
        d.stop_engine();
        d.set_starter(true);
        let mut rpm = Vec::new();
        let mut fired = None;
        for i in 0..(seconds / h) as usize {
            let out = d.step(0.0, Some(1.0), [0.0; 4], [0.0; 4], [1.0; 4], h);
            rpm.push(out.rpm);
            if fired.is_none() && !out.stalled {
                fired = Some(((i + 1) as f64 * h, out.rpm, out.crank_angle));
                d.set_starter(false);
            }
        }
        (rpm, fired)
    }

    fn crank_cold(oil: f64) -> (f64, Option<f64>) {
        let h = 1e-3;
        let p = params();
        let mean = |rpm: &[f64]| rpm[rpm.len() / 2..].iter().sum::<f64>() / (rpm.len() / 2) as f64;
        let mut d = Drivetrain::new(p.clone());
        d.set_oil_temperature(oil);
        let speed = {
            let (rpm, _) = crank_with(d.clone(), false, 2.0, h);
            mean(&rpm)
        };
        let (_, fired) = crank_with(d, true, 3.0, h);
        (speed, fired.map(|f| f.0))
    }

    #[test]
    fn cold_oil_raises_the_friction_and_slows_cranking() {
        let oil = OilParams::default();
        let c = |t: f64| t + ZERO_CELSIUS;
        assert!((oil.viscosity(c(40.0)) / 95.0 - 1.0).abs() < 1e-9 && (oil.viscosity(c(100.0)) / 14.0 - 1.0).abs() < 1e-9);
        assert_eq!(oil.friction_factor(oil.warm), 1.0);
        assert_eq!(oil.friction_factor(c(120.0)), 1.0, "the thermostat holds it warm");
        let f20 = oil.friction_factor(c(20.0));
        assert!((1.8..2.2).contains(&f20), "{f20}");
        let temps = [90.0, 40.0, 20.0, 0.0, -20.0];
        assert!(temps.windows(2).all(|w| oil.friction_factor(c(w[1])) > oil.friction_factor(c(w[0]))));
        let runs = temps.map(|t| crank_cold(c(t)));
        assert!(runs.windows(2).all(|w| w[1].0 < w[0].0), "{runs:?}");
        let (warm, cold) = (runs[0].1.expect("fires warm"), runs[2].1.expect("fires at 20 degC"));
        assert!(cold > warm, "{runs:?}");
        let mut d = Drivetrain::new(params());
        d.set_oil_temperature(c(130.0));
        assert_eq!(d.oil_temperature(), oil.warm);
    }

    #[test]
    fn a_cold_engine_warms_to_the_thermostat_and_stays_there() {
        let mut p = smooth();
        p.engine.oil.heat_capacity *= 0.1;
        let warm = p.engine.oil.warm;
        let h = 1e-3;
        let mut d = Drivetrain::new(p);
        d.set_lever(Some(NEUTRAL));
        d.set_oil_temperature(20.0 + ZERO_CELSIUS);
        let (mut t, mut last) = (0.0, d.oil_temperature());
        while d.oil_temperature() < warm && t < 600.0 {
            d.step(0.0, None, [0.0; 4], [0.0; 4], [1.0; 4], h);
            assert!(d.oil_temperature() >= last);
            last = d.oil_temperature();
            t += h;
        }
        assert!((60.0..400.0).contains(&t), "warm after {t:.0} s");
        for _ in 0..(10.0 / h) as usize {
            let out = d.step(0.0, None, [0.0; 4], [0.0; 4], [1.0; 4], h);
            assert_eq!(d.oil_temperature(), warm);
            assert!(!out.stalled);
        }
    }

    fn cold_start(p: DrivetrainParams, oil: f64, seconds: f64) -> (Option<f64>, f64) {
        let h = 1e-3;
        let mut d = Drivetrain::new(p);
        d.set_oil_temperature(oil);
        d.set_lever(Some(NEUTRAL));
        d.set_auto_start(false);
        d.stop_engine();
        d.set_starter(true);
        let mut fired = None;
        let mut rpm = 0.0;
        for i in 0..(seconds / h) as usize {
            let out = d.step(0.0, Some(1.0), [0.0; 4], [0.0; 4], [1.0; 4], h);
            if fired.is_none() && !out.stalled {
                fired = Some((i + 1) as f64 * h);
                d.set_starter(false);
            }
            rpm = if out.stalled { 0.0 } else { out.mean_rpm };
        }
        (fired, rpm)
    }

    #[test]
    fn cold_engines_catch_down_to_about_minus_20_and_fast_idle() {
        let c = |t: f64| t + ZERO_CELSIUS;
        let p = params();
        let (idle, oil) = (p.engine.idle_rpm, p.engine.oil.clone());
        assert_eq!(oil.idle_factor(oil.warm), 1.0);
        let (fired, warm) = cold_start(p.clone(), oil.warm, 3.0);
        assert!(fired.is_some_and(|t| t < 0.3) && (warm / idle - 1.0).abs() < 0.04, "warm: {fired:?}, {warm:.0} rpm");
        for t in [0.0, -10.0, -20.0] {
            let (fired, rpm) = cold_start(p.clone(), c(t), 3.0);
            let target = idle * oil.idle_factor(c(t));
            assert!(fired.is_some_and(|f| f < if t < -15.0 { 1.2 } else { 0.6 }), "{t} degC: {fired:?}");
            assert!(rpm > 1.3 * idle && rpm > 0.9 * target && rpm < target, "{t} degC: idles at {rpm:.0} rpm, target {target:.0}");
        }
        let (fired, rpm) = cold_start(p, c(-30.0), 3.0);
        assert!(fired.is_none() && rpm == 0.0, "-30 degC: {fired:?}, {rpm:.0} rpm");
    }

    #[test]
    fn a_stopped_engine_cools_to_the_air_and_a_running_one_stays_warm() {
        let p = params();
        let oil = p.engine.oil.clone();
        let air = 5.0 + ZERO_CELSIUS;
        let mut d = Drivetrain::new(p.clone());
        d.set_lever(Some(NEUTRAL));
        d.set_ambient_temperature(air);
        for _ in 0..10_000 {
            d.step(0.0, None, [0.0; 4], [0.0; 4], [1.0; 4], 1e-3);
            assert_eq!(d.oil_temperature(), oil.warm);
        }
        let mut cold_air = d.clone();
        cold_air.set_ambient_temperature(-20.0 + ZERO_CELSIUS);
        for _ in 0..10_000 {
            cold_air.step(0.0, None, [0.0; 4], [0.0; 4], [1.0; 4], 1e-3);
            assert_eq!(cold_air.oil_temperature(), oil.warm);
        }
        d.set_auto_start(false);
        d.stop_engine();
        let h = 0.01;
        let tau = oil.heat_capacity / oil.cooling;
        assert!((6000.0..9000.0).contains(&tau), "{tau:.0} s");
        for hour in 1..=3 {
            for _ in 0..(3600.0 / h) as usize {
                d.step(0.0, None, [0.0; 4], [0.0; 4], [1.0; 4], h);
            }
            let expected = air + (oil.warm - air) * (-f64::from(hour) * 3600.0 / tau).pexp();
            assert!((d.oil_temperature() - expected).abs() < 0.2, "after {hour} h: {:.2} K, expected {expected:.2}", d.oil_temperature());
            assert!(d.stalled());
        }
    }

    #[test]
    fn cranking_speed_swings_with_the_compressions_and_catches_at_top_dead_centre() {
        let p = params();
        let fire = p.engine.starter.fire_rpm;
        let mut means = Vec::new();
        for h in [1e-3, 1.0 / 360.0] {
            let (rpm, fired) = crank(p.clone(), false, 2.0, h);
            assert!(fired.is_none());
            let steady = &rpm[(1.0 / h) as usize..];
            let (lo, hi) = steady.iter().fold((f64::MAX, f64::MIN), |(lo, hi), &r| (lo.min(r), hi.max(r)));
            let mean = steady.iter().sum::<f64>() / steady.len() as f64;
            assert!((160.0..220.0).contains(&lo) && (340.0..400.0).contains(&hi), "h {h}: {lo:.0}-{hi:.0} rpm");
            let swings = frequency(steady, h);
            assert!((swings / (2.0 * mean / 60.0) - 1.0).abs() < 0.1, "h {h}: {swings:.1} Hz at {mean:.0} rpm");
            means.push(mean);
            let (_, fired) = crank(p.clone(), true, 1.0, h);
            let (t, rpm, angle) = fired.expect("never fired");
            let past = angle.rem_euclid(PI);
            assert!(rpm >= fire && (0.05..0.25).contains(&t) && past < rpm * RPM_TO_RAD_S * h + 1e-9, "h {h}: {t:.3} s, {rpm:.0} rpm, {past:.3} rad past TDC");
        }
        assert!((means[0] / means[1] - 1.0).abs() < 0.03, "{means:?}");
        let mut flat = p.clone();
        flat.engine.compression = None;
        let (rpm, _) = crank(flat.clone(), false, 2.0, 1e-3);
        assert!(rpm[1000..].iter().all(|r| (r - rpm[1999]).abs() < 1.0), "{}", rpm[1999]);
        let (_, fired) = crank(flat, true, 1.0, 1e-3);
        assert!(fired.is_some_and(|(t, ..)| t < 0.05), "{fired:?}");
    }

    fn nudge(p: &DrivetrainParams, angles: usize, seconds: f64, h: f64) -> (f64, f64, f64) {
        let ie = p.engine.inertia;
        let (mut energy, mut peak, mut last) = (0.0f64, 0.0f64, 0.0f64);
        for k in 0..angles {
            let mut d = Drivetrain::new(p.clone());
            d.set_auto_start(false);
            d.crank_angle = (k as f64 + 0.5) * CYCLE / angles as f64;
            d.stop_engine();
            d.omega = 0.1 * RPM_TO_RAD_S;
            let steps = (seconds / h) as usize;
            for i in 0..steps {
                let out = d.step(0.0, Some(1.0), [0.0; 4], [0.0; 4], [1.0; 4], h);
                energy = energy.max(0.5 * ie * d.omega * d.omega);
                peak = peak.max(out.rpm.abs());
                if i + (1.0 / h) as usize >= steps {
                    last = last.max(out.rpm.abs());
                }
            }
        }
        (energy, peak, last)
    }

    #[test]
    fn a_free_dead_crank_nudged_stays_where_it_is() {
        let p = params();
        let start = 0.5 * p.engine.inertia * (0.1 * RPM_TO_RAD_S).powi(2);
        for h in [1e-3, 1.0 / 360.0] {
            let (energy, peak, last) = nudge(&p, 200, 10.0, h);
            println!("h {h:.5}: most energy {energy:.3e} J (nudge {start:.3e}), peak {peak:.3} rpm, last second {last:.4} rpm");
            assert!(energy <= start * (1.0 + 1e-6) && last < 0.1, "h {h}: {energy:e} J, {peak} rpm, {last} rpm");
        }
    }

    #[test]
    fn a_weak_starter_is_too_slow_through_the_compressions_to_catch() {
        let mut p = params();
        let fire = p.engine.starter.fire_rpm;
        for (torque, catches) in [(50.0, false), (70.0, true)] {
            p.engine.starter.torque = torque;
            let (rpm, _) = crank(p.clone(), false, 3.0, 1e-3);
            let steady = &rpm[1500..];
            let lo = steady.iter().copied().fold(f64::MAX, f64::min);
            let mean = steady.iter().sum::<f64>() / steady.len() as f64;
            assert!(lo < fire && (mean >= fire) == catches, "{torque} N m: {lo:.0} rpm low, {mean:.0} mean");
            let (_, fired) = crank(p.clone(), true, 3.0, 1e-3);
            assert_eq!(fired.is_some(), catches, "{torque} N m: {fired:?}, {lo:.0} rpm low, {mean:.0} mean");
        }
    }

    #[test]
    fn the_car_files_starters_beat_their_compression() {
        let file = CAR;
        let car: crate::CarParams = toml::from_str(file).unwrap();
        let e = car.drivetrain().engine;
        let c = e.compression.expect("the car has [engine.compression]");
        let peak = (0..7200).map(|i| -c.torque(f64::from(i) * CYCLE / 7200.0)).fold(f64::MIN, f64::max);
        assert!(e.starter.torque > 1.2 * peak, "starter {} N m vs {peak:.0} N m", e.starter.torque);
    }

    fn in_fourth_clutch_floored() -> Rig {
        let p = params();
        let mut rig = Rig::new(p.clone(), 1e9);
        let w = 150.0 / 3.6 / 0.28;
        rig.dt.match_speed(w);
        rig.omegas = [w; 2];
        rig.dt.set_lever(Some(4));
        for _ in 0..50 {
            rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        }
        rig
    }

    #[test]
    fn dogs_bounce_out_above_their_energy_limit_until_the_lever_is_moved() {
        let p = params();
        let limit = p.gearbox.dog_bounce_energy.unwrap();
        let (ig, ii) = (p.driveline.inertia, p.gearbox.input_inertia);
        let mut rig = in_fourth_clutch_floored();
        rig.dt.set_lever(Some(3));
        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        assert!(out.gear == 3 && !out.dog_bounce && out.dog_energy < limit, "{out:?}");

        let mut rig = in_fourth_clutch_floored();
        let g = p.overall_ratio(1);
        rig.dt.set_lever(Some(1));
        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        assert!(out.dog_bounce && out.gear == NEUTRAL && !out.grinding && out.dog_energy > limit, "{out:?}");
        let reduced = ii * ig / (ig + g * g * ii);
        assert!((out.dog_impulse + g * (2.0 * reduced * limit).sqrt()).abs() < 1e-9, "{out:?}");
        assert_eq!((rig.dt.dog_bounces(), rig.dt.last_dog()), (1, (out.dog_impulse, out.dog_energy)));
        assert!(out.knocked_out);
        for _ in 0..200 {
            let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
            assert!(out.gear == NEUTRAL && !out.dog_bounce && !out.grinding && out.dog_impulse == 0.0, "{out:?}");
            assert!(out.knocked_out && !out.dog_ratchet);
        }
        rig.dt.set_lever(Some(NEUTRAL));
        assert!(!rig.step(0.0, Some(1.0), [0.0; 2], 1e-3).knocked_out);
        rig.dt.set_lever(Some(1));
        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        assert!(out.dog_bounce && rig.dt.dog_bounces() == 2, "{out:?}");
    }

    #[test]
    fn the_bounce_conserves_momentum_and_sequential_shifts_always_go_in() {
        let mut p = params();
        let mut rig = in_fourth_clutch_floored();
        let (ig, ii) = (p.driveline.inertia, p.gearbox.input_inertia);
        let g = p.overall_ratio(1);
        rig.dt.set_lever(Some(1));
        let momentum = |d: &Drivetrain| ig * d.gear_node_omega + g * ii * d.input_omega;
        let before = momentum(&rig.dt);
        rig.dt.gear = 1;
        let impulse = rig.dt.engage_dogs();
        assert!(impulse.bounced && (momentum(&rig.dt) - before).abs() < 1e-9 * before.abs(), "{impulse:?}");

        p.gearbox.dog_bounce_energy = Some(1.0);
        let mut rig = Rig::new(p, 1e9);
        let w = 6300.0 * RPM_TO_RAD_S / rig.dt.params().overall_ratio(1);
        rig.dt.match_speed(w);
        rig.omegas = [w; 2];
        let gear = rig.dt.gear();
        rig.dt.shift_up();
        let mut seen = 0.0;
        for _ in 0..300 {
            let out = rig.step(1.0, None, [0.0; 2], 1e-3);
            assert!(!out.dog_bounce);
            seen = f64::max(seen, out.dog_energy);
        }
        assert!(rig.dt.gear() == gear + 1 && seen > 1.0, "gear {}, {seen:.1} J", rig.dt.gear());
    }

    fn sequential_at_6300(p: DrivetrainParams) -> (Rig, i32) {
        let mut rig = Rig::new(p, 1e9);
        let w = 6300.0 * RPM_TO_RAD_S / rig.dt.params().overall_ratio(1);
        rig.dt.match_speed(w);
        rig.omegas = [w; 2];
        let gear = rig.dt.gear();
        (rig, gear)
    }

    #[test]
    fn barrel_upshifts_keep_the_clutch_closed() {
        for barrel in [true, false] {
            let mut p = params();
            let capacity = p.clutch.max_torque;
            if !barrel {
                p.gearbox.barrel = None;
            }
            let (mut rig, gear) = sequential_at_6300(p);
            rig.dt.shift_up();
            let mut cut = true;
            let out = loop {
                let out = rig.step(1.0, None, [0.0; 2], 1e-3);
                if out.gear != NEUTRAL {
                    break out;
                }
                cut &= out.indicated_power == 0.0;
            };
            assert!(cut && out.gear == gear + 1, "barrel {barrel}: {out:?}");
            if barrel {
                assert!((out.clutch_torque - capacity).abs() < 1e-9, "{out:?}");
            } else {
                assert!(out.clutch_torque.abs() < 0.05 * capacity, "{out:?}");
            }
        }
    }

    #[test]
    fn barrel_ratchets_until_the_dogs_go_in() {
        let mut p = params();
        let limit = 5.0;
        p.gearbox.barrel = Some(BarrelParams { ratchet_energy: limit, blip_wait: 0.1 });
        let (mut rig, gear) = sequential_at_6300(p);
        rig.dt.shift_up();
        let mut ratchets = 0;
        let mut engaged = None;
        for i in 0..1000 {
            let out = rig.step(1.0, None, [0.0; 2], 1e-3);
            assert!(!out.dog_bounce && !out.knocked_out, "{out:?}");
            if out.dog_ratchet {
                ratchets += 1;
                assert!(out.gear == NEUTRAL && out.dog_energy > limit && out.indicated_power == 0.0, "{out:?}");
            } else if out.gear != NEUTRAL && engaged.is_none() {
                assert!(out.dog_energy <= limit, "{out:?}");
                engaged = Some(i);
            }
        }
        assert!(ratchets > 1 && rig.dt.dog_ratchets() == ratchets && rig.dt.gear() == gear + 1, "{ratchets} ratchets, {engaged:?}");
    }

    #[test]
    fn barrel_downshifts_blip_to_the_revs() {
        let p = params();
        let mut rig = Rig::new(p, 1e9);
        let w = 3500.0 * RPM_TO_RAD_S / rig.dt.params().overall_ratio(3);
        rig.dt.match_speed(w);
        rig.omegas = [w; 2];
        let gear = rig.dt.gear();
        rig.dt.shift_down();
        let wants = rig.dt.params().overall_ratio(gear - 1) * w / RPM_TO_RAD_S;
        let out = loop {
            let out = rig.step(0.0, None, [0.0; 2], 1e-3);
            if out.gear != NEUTRAL {
                break out;
            }
        };
        assert!(out.gear == gear - 1 && out.dog_energy < 2.0, "{out:?}");
        assert!((rig.dt.rpm() - wants).abs() < 400.0, "{} rpm, wants {wants:.0}", rig.dt.rpm());
    }

    #[test]
    fn firing_pulses_add_nothing_over_a_cycle() {
        let mut p = params();
        let c = p.engine.compression.clone().unwrap();
        for steps in [5, 7, 36, 720] {
            let sweep = CYCLE / f64::from(steps);
            let net: f64 = (0..steps).map(|i| c.firing_ripple(0.3 + f64::from(i) * sweep, sweep, 150.0, ATMOSPHERE) * sweep).sum();
            assert!(net.abs() < 1e-9 * 150.0 * CYCLE, "{steps} steps: {net} J");
        }
        let at = |a: f64| c.firing_ripple(a, 1e-6, 150.0, ATMOSPHERE);
        let (peak, angle) = (0..3600).map(|i| (at(f64::from(i) * PI / 3600.0), f64::from(i) * PI / 3600.0)).fold((f64::MIN, 0.0), |m, x| if x.0 > m.0 { x } else { m });
        assert!(peak > 150.0 && angle > 0.0 && angle < 0.5 * PI, "{peak} N m at {angle} rad");
        let idle = |pulses: bool, p: &mut DrivetrainParams| {
            p.engine.compression.as_mut().unwrap().firing_pulses = pulses;
            let mut dt = Drivetrain::new(p.clone());
            dt.set_lever(Some(NEUTRAL));
            let (mut lo, mut hi, mut sum) = (f64::MAX, f64::MIN, 0.0);
            for i in 0..2000 {
                let out = dt.step(0.0, None, [0.0; 4], [0.0; 4], [1.0; 4], 1e-3);
                assert!(pulses || out.firing_torque == 0.0);
                if i >= 1000 {
                    (lo, hi, sum) = (lo.min(out.rpm), hi.max(out.rpm), sum + out.rpm);
                }
            }
            (lo, hi, sum / 1000.0)
        };
        let (lo, hi, mean) = idle(true, &mut p);
        let (lo0, hi0, mean0) = idle(false, &mut p);
        assert!(hi - lo > 10.0 && hi0 - lo0 < 1.0 && (mean - mean0).abs() < 5.0, "{lo:.0}-{hi:.0} ({mean:.0}) vs {lo0:.0}-{hi0:.0} ({mean0:.0})");
    }

    #[test]
    fn firing_pulses_cost_no_drive() {
        let (file, mass) = (CAR, 560.0);
        let car: CarParams = toml::from_str(file).unwrap();
        for h in [1e-3, 1.0 / 360.0] {
            let time = |pulses: bool| {
                let mut p = car.drivetrain();
                p.engine.compression.as_mut().unwrap().firing_pulses = pulses;
                let g = p.overall_ratio(4);
                let mut rig = Rig::new(p, 0.5 * mass * 0.3 * 0.3);
                let w = 3800.0 * RPM_TO_RAD_S / g;
                rig.dt.match_speed(w);
                rig.dt.gear = 4;
                rig.dt.omega = w * g;
                rig.omegas = [w; 2];
                let (mut t, mut from) = (0.0, None);
                let rpm = |rig: &Rig| 0.5 * (rig.omegas[0] + rig.omegas[1]) * g / RPM_TO_RAD_S;
                while rpm(&rig) < 6000.0 && t < 30.0 {
                    rig.step(1.0, None, [0.0; 2], h);
                    t += h;
                    if from.is_none() && rpm(&rig) >= 4000.0 {
                        from = Some(t);
                    }
                }
                t - from.unwrap()
            };
            let (on, off) = (time(true), time(false));
            let within = if h < 2e-3 { 2e-3 } else { 5e-3 };
            assert!((on / off - 1.0).abs() < within, "{h}: {on:.4} s on, {off:.4} s off");
        }
    }

    #[test]
    fn the_ecu_reads_the_mean_speed_over_a_firing_interval() {
        let p = params();
        assert!(p.engine.compression.as_ref().unwrap().firing_pulses, "on by default");
        for h in [1e-3, 1.0 / 360.0] {
            let mut dt = Drivetrain::new(p.clone());
            dt.set_lever(Some(NEUTRAL));
            let ([mut lo, mut hi], [mut mlo, mut mhi]) = ([f64::MAX, f64::MIN], [f64::MAX, f64::MIN]);
            let steps = (2.0 / h) as usize;
            for i in 0..steps {
                let out = dt.step(0.0, None, [0.0; 4], [0.0; 4], [1.0; 4], h);
                if i >= steps / 2 {
                    (lo, hi) = (lo.min(out.rpm), hi.max(out.rpm));
                    (mlo, mhi) = (mlo.min(out.mean_rpm), mhi.max(out.mean_rpm));
                }
            }
            assert!(hi - lo > 10.0 && mhi - mlo < 1.0, "{h}: crank {lo:.1}-{hi:.1}, ECU {mlo:.1}-{mhi:.1} rpm");
        }
        let mut s = Sweeps::new();
        for (a, t) in [(0.5, 0.01), (1.0, 0.01), (2.0, 0.01)] {
            s.push(a, t);
        }
        assert!((s.mean(2.5).unwrap() - 2.5 / 0.015).abs() < 1e-9);
        assert!((s.mean(10.0).unwrap() - 3.5 / 0.03).abs() < 1e-9, "all there is");
        assert_eq!(Sweeps::new().mean(1.0), None);
    }

    #[test]
    fn combustion_burns_over_the_wiebe_curve() {
        let c = params().engine.compression.unwrap();
        let n = 20_000;
        let d = BURN_ANGLE / f64::from(n);
        let integral: f64 = (0..n).map(|i| c.burn_rate(c.burn_start() + (f64::from(i) + 0.5) * d) * d).sum();
        assert!((integral - 1.0).abs() < 1e-6 && (c.burnt(c.burn_start() + BURN_ANGLE) - 1.0).abs() < 1e-12, "{integral}");
        let phi = 0.1;
        let fine: f64 = (0..n)
            .map(|i| c.burn_start() + (f64::from(i) + 0.5) * (phi - c.burn_start()) / f64::from(n))
            .map(|t| c.burn_rate(t) * c.volume(t).ppowf(POLYTROPIC - 1.0) * (phi - c.burn_start()) / f64::from(n))
            .sum();
        assert!((c.burn_integral(phi) / fine - 1.0).abs() < 1e-6, "{} vs {fine}", c.burn_integral(phi));
        let (unboosted, at) = c.firing_pressure(160.0, ATMOSPHERE);
        assert!(at > 10f64.to_radians() && at < 25f64.to_radians(), "peaks {:.1} deg after TDC", at.to_degrees());
        assert!((40e5..80e5).contains(&unboosted), "{} bar", unboosted / 1e5);
        let late = CompressionParams { spark_advance: 5.0, ..c.clone() };
        let (retarded, late_at) = late.firing_pressure(160.0, ATMOSPHERE);
        assert!(retarded < unboosted && late_at > at);
        let boosted = CompressionParams { intake_pressure: 2.0, ..c.clone() };
        let intake = boosted.intake(1.0, 1.0);
        assert!((intake - 2e5).abs() < 1.0 && (boosted.intake(1.0, 0.0) - ATMOSPHERE).abs() < 1.0 && c.intake(0.0, 1.0) < 0.3e5);
        assert!(boosted.firing_pressure(160.0, intake).0 > unboosted);
    }

    #[test]
    fn car_file_checks_shafts_compression_and_dogs() {
        let parse = |edit: &dyn Fn(String) -> String| -> Result<(), String> {
            let car: crate::CarParams = toml::from_str(&edit(CAR.to_owned())).map_err(|e| e.to_string())?;
            car.drivetrain().validate()
        };
        assert!(parse(&|s| s).is_ok());
        let each = |s: String| s.replace("stiffness = 12000.0", "stiffness = [7000.0, 5000.0]");
        assert!(parse(&each).is_ok());
        let car: crate::CarParams = toml::from_str(&each(CAR.to_owned())).unwrap();
        assert_eq!(car.drivetrain().shaft_stiffness()[2..], [7000.0, 5000.0]);
        let lengths = |s: String| s.replace("[driveline]", "[driveline]\nshaft_lengths = [0.4, 0.7]");
        assert!(parse(&lengths).is_ok());
        assert!(parse(&|s| lengths(each(s))).unwrap_err().contains("shaft_lengths"));
        assert!(parse(&|s| s.replace("[driveline]", "[driveline]\nshaft_diameters = [0.03, 0.03]")).is_err());
        assert!(parse(&|s| s.replace("[driveline]", "[driveline]\nshaft_lengths = [0.4, 0.0]")).is_err());
        assert!(parse(&|s| s.replace("spider_inertia = 0.002", "spider_inertia = -0.002")).is_err());
        assert!(parse(&|s| s.replace("ratio = 9.0", "ratio = 1.0")).unwrap_err().contains("compression"));
        assert!(parse(&|s| s.replace("loss = 0.3", "loss = 1.0")).is_err());
        assert!(parse(&|s| s.replace("cylinders = 4", "cylinders = 0")).is_err());
        assert!(parse(&|s| s.replace("loss = 0.3", "loss = 0.3\nfiring_order = [1, 3, 4, 2]")).is_err(), "unknown field");
        assert!(parse(&|s| s.replace("dog_bounce_energy = 80.0", "dog_bounce_energy = 0.0")).unwrap_err().contains("dog_bounce_energy"));
        assert!(parse(&|s| s.replace("ratchet_energy = 80.0", "ratchet_energy = 0.0")).unwrap_err().contains("barrel"));
        assert!(parse(&|s| s.replace("ratchet_energy = 80.0", "ratchet_energy = 80.0
blip_wait = -1.0")).unwrap_err().contains("barrel"));
    }

    #[test]
    fn a_car_file_says_how_its_box_shifts() {
        let gearbox = |edit: &dyn Fn(String) -> String| -> Result<ShiftMode, String> {
            let car: crate::CarParams = toml::from_str(&edit(CAR.to_owned())).map_err(|e| e.to_string())?;
            car.drivetrain().validate().map(|()| car.gearbox.shift)
        };
        let set = |mode: &'static str| move |s: String| s.replace("shift = \"either\"", &format!("shift = \"{mode}\""));
        let no_barrel = |s: String| s.replace("\n[gearbox.barrel]", "\n").replace("ratchet_energy = 80.0 # J", "");
        assert_eq!(gearbox(&|s| s), Ok(ShiftMode::Either));
        assert_eq!(gearbox(&set("sequential")), Ok(ShiftMode::Sequential));
        assert!(gearbox(&|s| no_barrel(set("sequential")(s))).unwrap_err().contains("sequential"));
        assert_eq!(gearbox(&|s| no_barrel(set("h-pattern")(s))), Ok(ShiftMode::HPattern));
        assert_eq!(gearbox(&|s| s.replace("shift = \"either\"", "")), Ok(ShiftMode::Either));
        assert!(gearbox(&set("paddles")).is_err());
        assert!(ShiftMode::HPattern.takes_shifter() && ShiftMode::Either.takes_shifter() && !ShiftMode::Sequential.takes_shifter());
    }

    const F4_LIKE_TURBO: TurboParams =
        TurboParams { na_share: 0.55, threshold_rpm: 2400.0, full_boost_rpm: 3000.0, spool_time: 0.18, decay_time: 0.8 };

    fn spool(t: &TurboParams, rpm: f64, throttle: f64, from: TurboState, seconds: f64) -> (TurboState, Option<f64>) {
        let (mut state, mut t90, dt) = (from, None, 1e-3);
        for k in 1..=(seconds / dt) as usize {
            t.step(&mut state, rpm, throttle, dt);
            if t90.is_none() && state.boost >= 0.9 {
                t90 = Some(k as f64 * dt);
            }
        }
        (state, t90)
    }

    #[test]
    fn turbo_boost_lags_a_throttle_step_less_at_higher_rpm() {
        let t = F4_LIKE_TURBO;
        let rise = |rpm: f64| spool(&t, rpm, 1.0, TurboState::default(), 10.0);
        let ((at_3500, t_3500), (at_4000, t_4000), (at_6000, t_6000)) = (rise(3500.0), rise(4000.0), rise(6000.0));
        let (t_3500, t_4000, t_6000) = (t_3500.unwrap(), t_4000.unwrap(), t_6000.unwrap());
        println!("to 90 % boost: {t_3500:.3} s at 3500 rpm, {t_4000:.3} s at 4000, {t_6000:.3} s at 6000");
        assert!((0.3..0.5).contains(&t_4000), "{t_4000} s at 4000 rpm");
        assert!(t_3500 > 1.2 * t_4000 && t_6000 < 0.8 * t_4000, "{t_3500} {t_4000} {t_6000}");
        for held in [at_3500, at_4000, at_6000] {
            assert!((held.boost - 1.0).abs() < 1e-9, "the wastegate holds full boost: {held:?}");
        }
        assert!(at_6000.wastegate > at_4000.wastegate && at_4000.wastegate > 0.0, "{at_4000:?} {at_6000:?}");
        let (low, never) = spool(&t, 2000.0, 1.0, TurboState::default(), 10.0);
        assert!(never.is_none() && low.boost == 0.0 && low.wastegate == 0.0, "below the threshold: {low:?}");
        let (little, _) = spool(&t, 2500.0, 1.0, TurboState::default(), 30.0);
        assert!(little.boost > 0.0 && little.boost < 0.2, "just over the threshold: {little:?}");
        let (lifted, _) = spool(&t, 6000.0, 0.0, at_6000, 0.8);
        assert!((lifted.boost - (-1.0f64).pexp()).abs() < 1e-6 && lifted.wastegate == 0.0, "spins down on decay_time: {lifted:?}");
        let (part, _) = spool(&t, 6000.0, 0.4, TurboState::default(), 10.0);
        assert!(part.boost > 0.0 && part.boost < 1.0, "part throttle, part boost: {part:?}");
    }

    #[test]
    fn a_turbo_engine_makes_its_na_share_until_the_boost_builds() {
        let mut turbo = smooth();
        turbo.engine.turbo = Some(TurboParams { threshold_rpm: 2000.0, full_boost_rpm: 2500.0, ..F4_LIKE_TURBO });
        let first = |p: DrivetrainParams| {
            let mut dt = Drivetrain::new(p);
            dt.set_lever(Some(NEUTRAL));
            dt.omega = 4000.0 * RPM_TO_RAD_S;
            dt.step(1.0, None, [0.0; 4], [0.0; 4], [1.0; 4], 1e-3)
        };
        let (with, without) = (first(turbo.clone()), first(smooth()));
        let na = 0.55 * without.engine_torque;
        assert!((with.engine_torque - na).abs() < 1e-9, "{} against {na}", with.engine_torque);
        assert!(with.boost > 0.0 && without.boost == 0.0 && without.wastegate == 0.0);

        let mass = 560.0;
        let time = |p: DrivetrainParams| {
            let g = p.overall_ratio(4);
            let mut rig = Rig::new(p, 0.5 * mass * 0.3 * 0.3);
            let w = 3000.0 * RPM_TO_RAD_S / g;
            rig.dt.match_speed(w);
            rig.dt.gear = 4;
            rig.dt.omega = w * g;
            rig.omegas = [w; 2];
            let mut t = 0.0;
            while 0.5 * (rig.omegas[0] + rig.omegas[1]) * g / RPM_TO_RAD_S < 5000.0 && t < 30.0 {
                rig.step(1.0, None, [0.0; 2], 1e-3);
                t += 1e-3;
            }
            (t, rig.dt.turbo())
        };
        let ((lagged, end), (instant, _)) = (time(turbo), time(smooth()));
        println!("4th, 3000 -> 5000 rpm: {lagged:.3} s with the turbo's lag, {instant:.3} s with full boost at once");
        assert!(lagged > instant + 0.1 && end.boost > 0.99, "{lagged} s vs {instant} s, {end:?}");
    }

    #[test]
    fn a_turbo_feeds_its_boost_to_the_firing_pulses() {
        let mut p = params();
        p.engine.compression.as_mut().unwrap().intake_pressure = 2.0;
        p.engine.turbo = Some(F4_LIKE_TURBO);
        let c = p.engine.compression.clone().unwrap();
        let pulse = |boost: f64| {
            let mut dt = Drivetrain::new(p.clone());
            dt.set_lever(Some(NEUTRAL));
            dt.omega = 4000.0 * RPM_TO_RAD_S;
            dt.crank_angle = 0.3;
            dt.s.turbo.boost = boost;
            dt.step(1.0, None, [0.0; 4], [0.0; 4], [1.0; 4], 1e-3).firing_torque
        };
        let swing = |boost: f64| {
            let indicated = F4_LIKE_TURBO.torque_share(boost) * p.full_throttle_torque(4000.0);
            c.firing_ripple(0.3, 4000.0 * RPM_TO_RAD_S * 1e-3, indicated, c.intake(1.0, boost))
        };
        assert!((c.intake(1.0, 0.5) - 1.5e5).abs() < 0.02e5 && c.intake(1.0, 0.0) < c.intake(1.0, 0.5));
        assert!(pulse(1.0) != pulse(0.0) && swing(1.0) != swing(0.0), "{} {}", pulse(1.0), pulse(0.0));
        assert_eq!(Drivetrain::new(params()).turbo(), TurboState::default(), "no turbo, no boost");
    }

    #[test]
    fn turbo_parameters_are_checked() {
        let mut p = params();
        assert!(p.validate().is_ok());
        for bad in [
            TurboParams { na_share: 1.0, ..F4_LIKE_TURBO },
            TurboParams { na_share: 0.0, ..F4_LIKE_TURBO },
            TurboParams { threshold_rpm: 3000.0, ..F4_LIKE_TURBO },
            TurboParams { spool_time: 0.0, ..F4_LIKE_TURBO },
            TurboParams { decay_time: -1.0, ..F4_LIKE_TURBO },
        ] {
            p.engine.turbo = Some(bad);
            assert!(p.validate().unwrap_err().contains("engine.turbo"), "{bad:?}");
        }
        let car = CAR.replace("[engine.compression]", "[engine.turbo]\nna_share = 0.55\nthreshold_rpm = 2400.0\nfull_boost_rpm = 3000.0\nspool_time = 0.18\ndecay_time = 0.8\n\n[engine.compression]");
        let car: CarParams = toml::from_str(&car).unwrap();
        assert_eq!(car.drivetrain().engine.turbo, Some(F4_LIKE_TURBO));
    }
}
