//! Brakes: pedal to line pressure to clamp force, pad friction against
//! temperature, and each corner's disc and pad temperatures (APE-188).
//!
//! # Torque
//!
//! The car file's `[brakes]` describes the hardware. The pedal (`brake` 0
//! ..= 1 of full travel) pushes a balance bar with `pedal.force x
//! pedal.ratio`; the bar puts `balance` of that on the front master
//! cylinder and the rest on the rear's, so each axle's line pressure is
//! its push-rod force over its master cylinder's bore area. Each opposed
//! caliper clamps both faces of its disc with that pressure on its pistons
//! (the bores of one side), and the brake torque on the wheel is
//!
//! ```text
//!   T = brake x 2 x p_line x A_pistons x mu(T_disc) x r_eff
//! ```
//!
//! with `r_eff` the pads' centre of pressure from the hub axis. The front
//! share of the braking (the bias) follows from the sizing and the bar; it
//! moves with temperature when the two axles' pads are at different
//! points of their curves. The torque is the brake's capacity: the wheel
//! applies it as a Coulomb clamp ([`crate::Wheel::integrate_spin`]), so a
//! locked wheel's brake slips no more and heats no more (the tire takes
//! the energy).
//!
//! The compact form, `max_torque` and `front_bias` alone, is the brakes as
//! they were before this model: constant friction, all four wheels' torque
//! at full pedal and the front share, no temperatures.
//!
//! # Temperatures
//!
//! Two lumped nodes per corner, each advanced by an exact exponential step
//! towards the temperature its links and heat would hold it at
//! (Gauss-Seidel, disc then pad, as the tires' `apex_tire::thermal`), so
//! the update is stable at any step and agrees between 360 Hz and 1 kHz:
//!
//! ```text
//!   friction power x (1 - pad share) ──> [disc] ──to_disc── [pad] <── friction power x pad share
//!                                         │  │  │             │
//!                       convection(v) ────┘  │  └── to_hub    └── convection(v): pads, pistons, caliper
//!                       radiation(T) ────────┘      (hub, wheel: at air temperature for now)
//! ```
//!
//! - **Friction power**: the torque the brake applies times the disc's
//!   slip against the pads, |omega|, over the step (the kinetic energy the
//!   brake takes from the wheel, exactly).
//! - **Convection**: `a + b v^0.8` [W/K] (turbulent forced convection over
//!   the disc and through its vanes), `v` the corner's speed over the
//!   ground: the duct and wheel-well airflow grow with the car's speed.
//! - **Radiation**: `eps sigma A (T^4 - T_air^4)`, as a conductance
//!   `eps sigma A (T^2 + T_air^2)(T + T_air)` taken at the start of the
//!   step (exact for the linearised step, so still unconditionally
//!   stable): what holds an iron disc below ~800 degC in a long stop.
//! - **Hub**: conduction through the bell and the wheel studs into the
//!   hub, upright and wheel. They are taken at air temperature; the heat
//!   flow is reported ([`BrakeOutput::hub_heat`]) for APE-87 to take into
//!   the rim and the tire's gas.
//!
//! Pad friction is a curve of `mu` against the disc's temperature (the
//! rubbing faces': the pads' bulk lags behind), linear between points,
//! held beyond the ends: low when cold, a working window, fade above it.
//! The pad node is tracked for its own sake (fluid boil, glow, wear later).
//!
//! **Every thermal number in the car files is an estimate** ([est]): the
//! disc masses from their dimensions, heat transfer from flat-plate
//! correlations, the friction curves the shape published for club and
//! endurance racing pads, not a measurement of either car's.

use apex_tire::Ambient;
use apex_tire::thermal::ZERO_CELSIUS;
use serde::Deserialize;

/// Stefan-Boltzmann constant [W/(m^2 K^4)].
const STEFAN_BOLTZMANN: f64 = 5.670_374e-8;

/// `[brakes]`: the hardware form (`pedal`, `front`, `rear`) or the compact
/// form (`max_torque`, `front_bias`), see the module docs.
#[derive(Debug, Clone, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct BrakeParams {
    /// Compact form: all four wheels' brake torque at full pedal [N m]
    /// and the front axle's share of it; constant friction, no
    /// temperatures.
    #[serde(default)]
    pub max_torque: Option<f64>,
    #[serde(default)]
    pub front_bias: Option<f64>,
    /// Hardware form: the pedal and balance bar, and each axle's brakes.
    #[serde(default)]
    pub pedal: Option<PedalParams>,
    #[serde(default)]
    pub front: Option<AxleBrakeParams>,
    #[serde(default)]
    pub rear: Option<AxleBrakeParams>,
}

/// `[brakes.pedal]`
#[derive(Debug, Clone, Copy, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PedalParams {
    /// Force on the pedal at full travel (`brake = 1`) [N]: the driver's
    /// hardest push, or a brake-by-wire actuator's full command.
    pub force: f64,
    /// Push-rod force over pedal force (pedal leverage, times a servo's
    /// assist if there is one) [-].
    pub ratio: f64,
    /// Balance bar: share of the push-rod force on the front master
    /// cylinder [-].
    pub balance: f64,
}

/// `[brakes.front]` or `[brakes.rear]`: one axle's two brakes, alike.
#[derive(Debug, Clone, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct AxleBrakeParams {
    /// The axle's master cylinder bore [mm].
    pub master_cylinder_mm: f64,
    /// Caliper piston bores on one side of the disc [mm]; the opposed
    /// caliper has as many on the other.
    pub pistons_mm: Vec<f64>,
    /// The pads' centre of pressure from the hub axis [m].
    pub effective_radius: f64,
    pub disc: DiscParams,
    pub pad: PadParams,
}

/// `[brakes.front.disc]`: the disc's heat capacity and how it cools.
#[derive(Debug, Clone, Copy, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct DiscParams {
    /// [J/K]: mass times specific heat.
    pub heat_capacity: f64,
    /// Convection to the air, `a + b v^0.8` [W/K], v the corner's speed
    /// over the ground [m/s].
    pub convection: [f64; 2],
    /// Area that radiates to the surroundings [m^2] and its emissivity [-].
    pub radiating_area: f64,
    pub emissivity: f64,
    /// Conduction into the hub, wheel and upright [W/K].
    pub to_hub: f64,
}

/// `[brakes.front.pad]`: both pads of a caliper, its pistons and backing
/// plates, and the friction they make.
#[derive(Debug, Clone, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PadParams {
    /// [J/K]
    pub heat_capacity: f64,
    /// Conductance between the pads and the disc through the friction
    /// faces [W/K].
    pub to_disc: f64,
    /// Pads and caliper to the air, `a + b v^0.8` [W/K].
    pub convection: [f64; 2],
    /// Share of the friction power that goes into the pads [-]; the rest
    /// into the disc.
    pub heat_share: f64,
    /// Friction coefficient against the disc temperature: [degC, mu]
    /// points, temperatures increasing; linear between, held beyond the
    /// ends.
    pub mu_by_temperature_c: Vec<[f64; 2]>,
}

/// A corner's brake temperatures [K].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BrakeTemperatures {
    pub disc: f64,
    pub pad: f64,
}

impl BrakeTemperatures {
    /// Disc and pad at `t` [K].
    pub fn uniform(t: f64) -> Self {
        Self { disc: t, pad: t }
    }
}

/// A corner's brake over a step.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct BrakeOutput {
    /// Torque the brake could apply this step (its clamp's capacity) [N m].
    pub capacity: f64,
    /// Friction power in the brake over the step [W].
    pub power: f64,
    /// Pad friction relative to the window's (the nominal) [-]: 1 in the
    /// window and always without temperatures (the compact form).
    pub friction: f64,
    /// Temperatures after the step; None for the compact form.
    pub temperatures: Option<BrakeTemperatures>,
    /// Heat conducted from the disc into the hub over the step [W].
    pub hub_heat: f64,
}

/// One axle's brakes, as the car uses them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AxleBrake<'a> {
    /// Compact form: all four wheels' torque at full pedal [N m] and this
    /// wheel's share of it (the computation as before the hardware form,
    /// bit for bit).
    Constant { max_torque: f64, share: f64 },
    Hardware { clamp: f64, axle: &'a AxleBrakeParams },
}

impl BrakeParams {
    /// The compact form.
    pub fn constant(max_torque: f64, front_bias: f64) -> Self {
        Self { max_torque: Some(max_torque), front_bias: Some(front_bias), pedal: None, front: None, rear: None }
    }

    /// Whether the file gives the hardware (temperatures modelled).
    pub fn has_hardware(&self) -> bool {
        self.pedal.is_some()
    }

    pub fn validate(&self) -> Result<(), String> {
        match (self.max_torque, self.front_bias, &self.pedal, &self.front, &self.rear) {
            (Some(t), Some(b), None, None, None) => {
                if t.is_nan() || t < 0.0 {
                    return Err("brakes.max_torque must be >= 0".into());
                }
                if !(0.0..=1.0).contains(&b) {
                    return Err("brakes.front_bias must be in [0, 1]".into());
                }
                Ok(())
            }
            (None, None, Some(p), Some(f), Some(r)) => {
                let checks = [
                    (p.force > 0.0, "brakes.pedal.force must be > 0"),
                    (p.ratio > 0.0, "brakes.pedal.ratio must be > 0"),
                    ((0.0..=1.0).contains(&p.balance), "brakes.pedal.balance must be in [0, 1]"),
                ];
                if let Some((_, msg)) = checks.iter().find(|(ok, _)| !ok) {
                    return Err((*msg).to_owned());
                }
                f.validate().map_err(|e| format!("brakes.front.{e}"))?;
                r.validate().map_err(|e| format!("brakes.rear.{e}"))
            }
            _ => Err("brakes: give either max_torque and front_bias (constant friction), or [brakes.pedal], [brakes.front] and [brakes.rear] (the hardware, with temperatures), not a mix".into()),
        }
    }

    /// The axle's brakes.
    pub fn axle(&self, front: bool) -> AxleBrake<'_> {
        match (&self.pedal, if front { &self.front } else { &self.rear }) {
            (Some(p), Some(axle)) => {
                let share = if front { p.balance } else { 1.0 - p.balance };
                AxleBrake::Hardware { clamp: p.force * p.ratio * share / axle.master_cylinder_area() * axle.piston_area(), axle }
            }
            _ => {
                let bias = self.front_bias.unwrap_or(0.5);
                AxleBrake::Constant { max_torque: self.max_torque.unwrap_or(0.0), share: if front { bias } else { 1.0 - bias } / 2.0 }
            }
        }
    }

    /// Line pressure at full pedal [Pa]; None for the compact form.
    pub fn line_pressure(&self, front: bool) -> Option<f64> {
        let p = self.pedal.as_ref()?;
        let axle = if front { self.front.as_ref()? } else { self.rear.as_ref()? };
        Some(p.force * p.ratio * if front { p.balance } else { 1.0 - p.balance } / axle.master_cylinder_area())
    }

    /// One wheel's brake torque at full pedal, its pads at their nominal
    /// (the window's) friction [N m].
    pub fn nominal_wheel_torque(&self, front: bool) -> f64 {
        match self.axle(front) {
            AxleBrake::Constant { max_torque, share } => max_torque * share,
            AxleBrake::Hardware { clamp, axle } => 2.0 * clamp * axle.pad.nominal_mu() * axle.effective_radius,
        }
    }

    /// All four wheels' brake torque at full pedal, the pads in their
    /// window [N m] (the compact form's `max_torque`).
    pub fn max_torque(&self) -> f64 {
        2.0 * (self.nominal_wheel_torque(true) + self.nominal_wheel_torque(false))
    }

    /// The front axle's share of [`Self::max_torque`] (the compact form's
    /// `front_bias`).
    pub fn front_bias(&self) -> f64 {
        let total = self.max_torque();
        if total > 0.0 { 2.0 * self.nominal_wheel_torque(true) / total } else { 0.5 }
    }
}

impl AxleBrake<'_> {
    /// Torque capacity [N m] at `pedal` (0..=1) with the disc at `disc`
    /// [K] (ignored by the compact form), and the friction relative to
    /// nominal.
    pub fn torque(&self, pedal: f64, disc: f64) -> (f64, f64) {
        match *self {
            AxleBrake::Constant { max_torque, share } => (pedal * max_torque * share, 1.0),
            AxleBrake::Hardware { clamp, axle } => {
                let mu = axle.pad.mu(disc);
                (pedal * 2.0 * clamp * mu * axle.effective_radius, mu / axle.pad.nominal_mu())
            }
        }
    }
}

fn circle_area(d_mm: f64) -> f64 {
    std::f64::consts::FRAC_PI_4 * (d_mm * 1e-3).powi(2)
}

impl AxleBrakeParams {
    /// [m^2]
    pub fn master_cylinder_area(&self) -> f64 {
        circle_area(self.master_cylinder_mm)
    }

    /// Piston area on one side of the disc [m^2].
    pub fn piston_area(&self) -> f64 {
        self.pistons_mm.iter().map(|&d| circle_area(d)).sum()
    }

    fn validate(&self) -> Result<(), String> {
        let d = &self.disc;
        let p = &self.pad;
        let mu = &p.mu_by_temperature_c;
        let checks = [
            (self.master_cylinder_mm > 0.0, "master_cylinder_mm must be > 0"),
            (!self.pistons_mm.is_empty() && self.pistons_mm.iter().all(|&b| b > 0.0), "pistons_mm must list one or more bores > 0"),
            (self.effective_radius > 0.0 && self.effective_radius < 1.0, "effective_radius must be in (0, 1) m"),
            (d.heat_capacity > 0.0, "disc.heat_capacity must be > 0"),
            (d.convection.iter().all(|&x| x >= 0.0), "disc.convection must be >= 0"),
            (d.radiating_area >= 0.0, "disc.radiating_area must be >= 0"),
            ((0.0..=1.0).contains(&d.emissivity), "disc.emissivity must be in [0, 1]"),
            (d.to_hub >= 0.0, "disc.to_hub must be >= 0"),
            (p.heat_capacity > 0.0, "pad.heat_capacity must be > 0"),
            (p.to_disc >= 0.0, "pad.to_disc must be >= 0"),
            (p.convection.iter().all(|&x| x >= 0.0), "pad.convection must be >= 0"),
            ((0.0..=1.0).contains(&p.heat_share), "pad.heat_share must be in [0, 1]"),
            (!mu.is_empty(), "pad.mu_by_temperature_c needs at least one [degC, mu] point"),
            (mu.windows(2).all(|w| w[1][0] > w[0][0]), "pad.mu_by_temperature_c: temperatures must increase"),
            (mu.iter().all(|q| q[1] > 0.0 && q[1] < 2.0), "pad.mu_by_temperature_c: mu must be in (0, 2)"),
            (mu.iter().all(|q| q[0] > -ZERO_CELSIUS), "pad.mu_by_temperature_c: temperatures must be above absolute zero"),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err((*msg).to_owned()),
            None => Ok(()),
        }
    }

    /// Brakes as after an out-lap: disc and pad soaked at the middle of
    /// the pads' window (friction nominal).
    pub fn warm(&self) -> BrakeTemperatures {
        let (lo, hi) = self.pad.window();
        BrakeTemperatures::uniform(0.5 * (lo + hi))
    }

    /// Disc and pad conductances to the air [W/K] at `speed` [m/s].
    fn convection(&self, speed: f64) -> (f64, f64) {
        let v = speed.abs().powf(0.8);
        let ([da, db], [pa, pb]) = (self.disc.convection, self.pad.convection);
        (da + db * v, pa + pb * v)
    }

    /// Radiation as a conductance to the air at disc temperature `disc`
    /// [W/K]: `eps sigma A (T^4 - Ta^4) = G (T - Ta)`.
    fn radiation(&self, disc: f64, air: f64) -> f64 {
        let d = &self.disc;
        d.emissivity * STEFAN_BOLTZMANN * d.radiating_area * (disc * disc + air * air) * (disc + air)
    }

    /// Advance `state` by `dt` with the friction power `power` [W], the
    /// corner moving at `speed` [m/s] through `ambient`. Returns the heat
    /// conducted into the hub over the step [W].
    pub fn step(&self, state: &mut BrakeTemperatures, power: f64, speed: f64, ambient: &Ambient, dt: f64) -> f64 {
        let air = ambient.air;
        let (h_disc, h_pad) = self.convection(speed);
        let power = power.max(0.0);
        let to_pad = self.pad.heat_share * power;
        let rad = self.radiation(state.disc, air);
        let s = state;
        s.disc = relax(s.disc, self.disc.heat_capacity, power - to_pad, &[(self.pad.to_disc, s.pad), (h_disc + rad + self.disc.to_hub, air)], dt);
        s.pad = relax(s.pad, self.pad.heat_capacity, to_pad, &[(self.pad.to_disc, s.disc), (h_pad, air)], dt);
        self.disc.to_hub * (s.disc - air)
    }

    /// Steady state under constant `power` [W] at `speed` [m/s]: what
    /// [`Self::step`] converges to (radiation solved exactly, by
    /// bisection on the disc's balance).
    pub fn steady_state(&self, power: f64, speed: f64, ambient: &Ambient) -> BrakeTemperatures {
        let air = ambient.air;
        let (h_disc, h_pad) = self.convection(speed);
        let (g, to_pad) = (self.pad.to_disc, self.pad.heat_share * power.max(0.0));
        let pad = |disc: f64| if g + h_pad > 0.0 { (to_pad + g * disc + h_pad * air) / (g + h_pad) } else { air };
        // Heat left in the disc at `disc`: decreasing, so bisect.
        let excess = |disc: f64| {
            power.max(0.0) - to_pad + g * (pad(disc) - disc) - (h_disc + self.disc.to_hub) * (disc - air) - self.radiation(disc, air) * (disc - air)
        };
        let (mut lo, mut hi) = (air, air + 1e5);
        for _ in 0..200 {
            let mid = 0.5 * (lo + hi);
            if excess(mid) > 0.0 { lo = mid } else { hi = mid }
        }
        let disc = 0.5 * (lo + hi);
        BrakeTemperatures { disc, pad: pad(disc) }
    }
}

impl PadParams {
    /// Friction coefficient with the disc at `disc` [K].
    pub fn mu(&self, disc: f64) -> f64 {
        let c = disc - ZERO_CELSIUS;
        let pts = &self.mu_by_temperature_c;
        match pts.iter().position(|q| q[0] > c) {
            None => pts[pts.len() - 1][1],
            Some(0) => pts[0][1],
            Some(k) => {
                let ([t0, m0], [t1, m1]) = (pts[k - 1], pts[k]);
                m0 + (m1 - m0) * (c - t0) / (t1 - t0)
            }
        }
    }

    /// The curve's highest friction: the window's, what the compact form's
    /// torque corresponds to.
    pub fn nominal_mu(&self) -> f64 {
        self.mu_by_temperature_c.iter().map(|q| q[1]).fold(0.0, f64::max)
    }

    /// The window: the lowest and highest temperature at the nominal
    /// friction [K].
    pub fn window(&self) -> (f64, f64) {
        let top = self.nominal_mu();
        let at_top = self.mu_by_temperature_c.iter().filter(|q| q[1] == top).map(|q| q[0] + ZERO_CELSIUS);
        let lo = at_top.clone().fold(f64::INFINITY, f64::min);
        let hi = at_top.fold(f64::NEG_INFINITY, f64::max);
        (lo, hi)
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

#[cfg(test)]
mod tests {
    use super::*;

    /// A solid iron disc in the FF1600's size (the car file's values).
    fn axle() -> AxleBrakeParams {
        AxleBrakeParams {
            master_cylinder_mm: 15.875,
            pistons_mm: vec![41.275],
            effective_radius: 0.105,
            disc: DiscParams { heat_capacity: 1200.0, convection: [0.7, 0.65], radiating_area: 0.074, emissivity: 0.55, to_hub: 0.8 },
            pad: PadParams {
                heat_capacity: 200.0,
                to_disc: 1.5,
                convection: [0.3, 0.12],
                heat_share: 0.08,
                mu_by_temperature_c: vec![[20.0, 0.37], [100.0, 0.41], [200.0, 0.45], [550.0, 0.45], [650.0, 0.41], [750.0, 0.33], [850.0, 0.26]],
            },
        }
    }

    fn run(a: &AxleBrakeParams, mut s: BrakeTemperatures, power: f64, speed: f64, seconds: f64, dt: f64) -> BrakeTemperatures {
        for _ in 0..(seconds / dt).round() as usize {
            a.step(&mut s, power, speed, &Ambient::default(), dt);
        }
        s
    }

    #[test]
    fn friction_curve_window_and_ends() {
        let p = axle().pad;
        let c = |t: f64| p.mu(t + ZERO_CELSIUS);
        assert_eq!(p.nominal_mu(), 0.45);
        assert!((c(-10.0) - 0.37).abs() < 1e-12 && (c(20.0) - 0.37).abs() < 1e-12, "held below the first point");
        assert!((c(150.0) - 0.43).abs() < 1e-12);
        assert!((c(350.0) - 0.45).abs() < 1e-12);
        assert!((c(700.0) - 0.37).abs() < 1e-12);
        assert!((c(1200.0) - 0.26).abs() < 1e-12, "held above the last point");
        let (lo, hi) = p.window();
        assert_eq!((lo - ZERO_CELSIUS, hi - ZERO_CELSIUS), (200.0, 550.0));
        assert_eq!(axle().warm(), BrakeTemperatures::uniform(375.0 + ZERO_CELSIUS));
    }

    #[test]
    fn converges_to_the_exact_steady_state_and_balances_energy() {
        let a = axle();
        let amb = Ambient::default();
        let (power, speed) = (3000.0, 30.0);
        let exact = a.steady_state(power, speed, &amb);
        let s = run(&a, BrakeTemperatures::uniform(amb.air), power, speed, 3000.0, 1e-3);
        assert!((s.disc - exact.disc).abs() < 0.01 && (s.pad - exact.pad).abs() < 0.01, "{s:?} vs {exact:?}");
        assert!(exact.disc > exact.pad && exact.pad > amb.air, "{exact:?}");
        // Everything that goes in leaves through the air and the hub.
        let (hd, hp) = a.convection(speed);
        let d = &a.disc;
        let out = (hd + d.to_hub) * (exact.disc - amb.air)
            + d.emissivity * STEFAN_BOLTZMANN * d.radiating_area * (exact.disc.powi(4) - amb.air.powi(4))
            + hp * (exact.pad - amb.air);
        assert!((out - power).abs() < 1e-6 * power, "{out} vs {power}");
    }

    /// The same heating at 1 kHz and 360 Hz, and with radiation dominant
    /// (a disc near 800 degC) the step stays stable at 10 Hz.
    #[test]
    fn step_rate_does_not_matter() {
        let a = axle();
        let start = BrakeTemperatures::uniform(Ambient::default().air);
        let fast = run(&a, start, 40e3, 20.0, 5.0, 1e-3);
        let slow = run(&a, start, 40e3, 20.0, 5.0, 1.0 / 360.0);
        let rise = fast.disc - start.disc;
        assert!(rise > 100.0, "{fast:?}");
        assert!((fast.disc - slow.disc).abs() < 0.005 * rise, "{fast:?} vs {slow:?}");
        assert!((fast.pad - slow.pad).abs() < 0.01 * (fast.pad - start.pad));
        let hot = BrakeTemperatures::uniform(1100.0);
        let coarse = run(&a, hot, 0.0, 0.0, 60.0, 0.1);
        let fine = run(&a, hot, 0.0, 0.0, 60.0, 1e-3);
        assert!(coarse.disc < hot.disc && (coarse.disc - fine.disc).abs() < 0.01 * (hot.disc - fine.disc), "{coarse:?} vs {fine:?}");
    }

    /// Energy stored: a stop's heat raises the disc by about its share
    /// over its heat capacity (the stop is short against the cooling).
    #[test]
    fn a_stop_heats_the_disc_by_its_energy() {
        let a = axle();
        let start = BrakeTemperatures::uniform(Ambient::default().air);
        // 100 kJ over 2 s, slowing from 30 m/s.
        let mut s = start;
        for k in 0..2000 {
            let v = 30.0 * (1.0 - f64::from(k) / 2000.0);
            a.step(&mut s, 50e3, v, &Ambient::default(), 1e-3);
        }
        let ideal = 100e3 * (1.0 - a.pad.heat_share) / a.disc.heat_capacity;
        let rise = s.disc - start.disc;
        assert!(rise < ideal && rise > 0.9 * ideal, "{rise} vs {ideal}");
        // And it cools faster at speed.
        let still = run(&a, s, 0.0, 0.0, 30.0, 1e-3);
        let moving = run(&a, s, 0.0, 40.0, 30.0, 1e-3);
        assert!(moving.disc < still.disc && still.disc < s.disc, "{moving:?} {still:?}");
    }

    #[test]
    fn torque_from_pressure_clamp_friction_and_radius() {
        let p = PedalParams { force: 600.0, ratio: 3.5, balance: 0.5 };
        let b = BrakeParams { max_torque: None, front_bias: None, pedal: Some(p), front: Some(axle()), rear: Some(axle()) };
        b.validate().unwrap();
        // 1050 N on a 5/8 in bore: 53.0 bar; on a 1 5/8 in piston, 7.1 kN
        // a face; x 2 x 0.45 x 0.105 m = 671 N m a wheel.
        let line = b.line_pressure(true).unwrap();
        assert!((line / 1e5 - 53.05).abs() < 0.01, "{line}");
        let t = b.nominal_wheel_torque(true);
        assert!((t - 2.0 * line * axle().piston_area() * 0.45 * 0.105).abs() < 1e-9 && (t - 670.76).abs() < 0.01, "{t}");
        assert_eq!(b.front_bias(), 0.5);
        assert!((b.max_torque() - 4.0 * t).abs() < 1e-9);
        let (half, friction) = b.axle(true).torque(0.5, 20.0 + ZERO_CELSIUS);
        assert!((half - 0.5 * t * 0.37 / 0.45).abs() < 1e-9 && (friction - 0.37 / 0.45).abs() < 1e-12);
        // The compact form: as before, no temperatures.
        let c = BrakeParams::constant(2000.0, 0.6);
        c.validate().unwrap();
        assert_eq!(c.axle(true).torque(0.5, 0.0), (300.0, 1.0));
        assert_eq!(c.axle(false).torque(1.0, 1e4), (400.0, 1.0));
        assert_eq!((c.max_torque(), c.front_bias()), (2000.0, 0.6));
        // A mix is refused, as are bad values.
        assert!(BrakeParams { pedal: Some(p), ..c.clone() }.validate().unwrap_err().contains("not a mix"));
        assert!(BrakeParams::constant(2000.0, 1.2).validate().unwrap_err().contains("front_bias"));
        let mut bad = b.clone();
        bad.rear.as_mut().unwrap().pad.mu_by_temperature_c = vec![[100.0, 0.4], [50.0, 0.4]];
        assert!(bad.validate().unwrap_err().contains("brakes.rear.pad.mu_by_temperature_c"));
    }
}
