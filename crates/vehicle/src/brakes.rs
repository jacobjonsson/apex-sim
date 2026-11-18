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
//! The pads' own node drives the caliper's and their wear.
//!
//! # Fluid boil (APE-222)
//!
//! A third node per corner, the caliper body with the fluid behind its
//! pistons, takes heat from the pads through the pistons and backing
//! plates (`caliper.to_pad`, more as the pads wear thin: less friction
//! material insulates them) and loses it to the air:
//!
//! ```text
//!   [pad] ──to_pad(wear)── [caliper + fluid] ── convection(v)
//! ```
//!
//! Above the fluid's boiling point ([`FluidParams`]: dry, wet, and the
//! water it has taken up) it boils: vapour builds in the caliper, a volume
//! that grows with how far past boiling the fluid is, and condenses again
//! as it cools. The vapour is compressible, so the master cylinder must
//! sweep it away before the line pressure rises: the pedal travels
//! further for the same push (a long pedal, [`BrakeOutput::pedal_travel`]),
//! and once the stroke is used up the pressure goes no higher (the pedal
//! on the floor):
//!
//! ```text
//!   travel = (brake x full_pedal_cm3 + vapour) / swept      (at most 1)
//!   brake <= (swept - vapour) / full_pedal_cm3               (what reaches the pads)
//! ```
//!
//! with `swept` the master cylinder's bore times its stroke and
//! `full_pedal_cm3` the fluid a sound circuit takes at full pedal (hoses
//! swelling, seals, pads and calipers giving), both per axle; the vapour
//! is both of that axle's calipers'.
//!
//! Boiling takes its latent heat from the caliper and condensing gives it
//! back (APE-238): [`VAPOUR_LATENT_HEAT`] per cubic metre of vapour, the
//! vapour at about atmospheric pressure (the line between stops), so a
//! few joules: it changes the caliper by hundredths of a kelvin. The
//! fluid's age sets the water it has taken up
//! ([`FluidParams::water_after_months`]).
//!
//! ## The pedal's sensor (APE-238)
//!
//! `brake` is what the driver's pedal measures, and the circuit takes it
//! one of two ways ([`PedalSensor`]):
//!
//! - **Force** (a load-cell pedal, and the robots; the default): `brake`
//!   is the push, so the pressure follows it until the stroke is used up,
//!   as above. The long pedal shows only as [`BrakeOutput::pedal_travel`]
//!   and, on the floor, as the capped pressure: a rig pedal whose own
//!   travel is set by its elastomer cannot move further.
//! - **Travel**: `brake` is taken as the pedal's position, the rig pedal's
//!   stop `reserve` past a sound circuit's full pedal. The fluid the
//!   master cylinder pushes is `brake x (1 + reserve) x full_pedal_cm3`
//!   and the vapour must be swept before it presses the pads:
//!
//!   ```text
//!   displaced = min(brake x (1 + reserve) x full_pedal_cm3, swept)
//!   brake    -> clamp((displaced - vapour) / full_pedal_cm3, 0, 1)
//!   travel    = displaced / swept
//!   ```
//!
//!   A sound circuit gives full pressure at `brake = 1 / (1 + reserve)`;
//!   with vapour the brakes bite later in the pedal and less at its stop,
//!   which a load-cell pedal's driver feels as a push that does less: the
//!   long pedal moved from travel into force.
//!
//! # Pad wear (APE-222)
//!
//! Each pad loses friction material in proportion to the friction energy
//! through its brake, at a rate that climbs with the pads' temperature
//! (the binder breaks down above the window:
//! `pad.wear_mm_per_mj_by_temperature_c`). A pad worn to its backing plate
//! grips as steel on iron ([`BACKING_PLATE_MU`]) at most, phased in over
//! its last half millimetre. As the friction material goes, so does its
//! share of the pads' heat capacity ([`FRICTION_MATERIAL_HEAT_SHARE`] of
//! it when new, APE-238): worn pads heat faster.
//!
//! **Every thermal number in the car files is an estimate** ([est]): the
//! disc masses from their dimensions, heat transfer from flat-plate
//! correlations, the friction curves the shape published for club and
//! endurance racing pads, not a measurement of either car's.

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use apex_tire::Ambient;
use apex_tire::thermal::ZERO_CELSIUS;
use serde::Deserialize;

/// Stefan-Boltzmann constant [W/(m^2 K^4)].
const STEFAN_BOLTZMANN: f64 = 5.670_374e-8;

/// Friction of a pad's steel backing plate on the disc, worn through [-]
/// [est: dry steel on cast iron, 0.2-0.3].
pub const BACKING_PLATE_MU: f64 = 0.2;
/// Friction material left below which the backing plate takes over [m].
const BACKING_PLATE_ONSET: f64 = 0.5e-3;
/// Backing plate and shim behind the friction material [m] [est]: what
/// still insulates the pistons when the pads are worn through.
const BACKING_PLATE: f64 = 3e-3;
/// Water in the fluid at its wet boiling point [% by volume]: the
/// FMVSS 116 humidification test's.
pub const WET_WATER_PERCENT: f64 = 3.7;
/// Time constants of boiling (vapour building) and of condensing [s]
/// [est]: the vapour follows the fluid's temperature closely as it boils
/// and goes back to liquid slowly once the caliper has cooled.
const BOIL_TAU: f64 = 0.5;
const CONDENSE_TAU: f64 = 5.0;
/// The speed [`AxleBrakeParams::warm`] takes the caliper's cooling at
/// [m/s].
const WARM_SPEED: f64 = 40.0;
/// Heat to boil off one cubic metre of vapour at about atmospheric
/// pressure [J/m^3] [est]: a glycol-ether fluid's vapour (M ~0.16 kg/mol,
/// ~3 kg/m^3 at 1 bar and 550 K) at ~370 kJ/kg, or the water in a wet
/// fluid (~0.45 kg/m^3 at 490 K) at 2.26 MJ/kg: both ~1 J/cm^3.
pub const VAPOUR_LATENT_HEAT: f64 = 1.1e6;
/// Share of a new pad's heat capacity in its friction material [-] [est:
/// 2 x 12 mm of ~2.5 g/cm^3 material at ~1 kJ/(kg K) against the steel
/// backing plates and pistons]; it goes as the pads wear.
pub const FRICTION_MATERIAL_HEAT_SHARE: f64 = 0.5;
/// Water a fluid takes up in a year [% by volume] [est: DOT 4 in a sealed
/// system, ~2 % a year: wet ([`WET_WATER_PERCENT`]) in under two years].
pub const WATER_PERCENT_PER_YEAR: f64 = 2.0;
/// How far past a sound circuit's full pedal a travel-sensing pedal's
/// stop goes by default ([`PedalSensor::Travel`]) [-].
pub const DEFAULT_PEDAL_RESERVE: f64 = 0.25;

/// What the driver's pedal measures, and so how `brake` reaches the
/// circuit (module docs: the pedal's sensor).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum PedalSensor {
    /// The push (a load cell): pressure follows it until the stroke is
    /// used up.
    #[default]
    Force,
    /// The pedal's position, its stop `reserve` past a sound circuit's
    /// full pedal: vapour takes up the top of its travel.
    Travel { reserve: f64 },
}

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
    /// Hardware form, optional: the brake fluid, for boiling (APE-222).
    /// Needs each axle's `caliper`, `master_cylinder_stroke_mm` and
    /// `full_pedal_cm3`.
    #[serde(default)]
    pub fluid: Option<FluidParams>,
    /// Hardware form, optional: the ABS and its hydraulic unit (APE-264,
    /// [`crate::aids`]), which ESC and traction control brake through.
    #[serde(default)]
    pub abs: Option<crate::aids::AbsParams>,
}

/// `[brakes.fluid]`: the brake fluid (APE-222).
#[derive(Debug, Clone, Copy, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct FluidParams {
    /// Equilibrium reflux boiling point fresh (dry) and with
    /// [`WET_WATER_PERCENT`] of water taken up (wet) [degC].
    pub dry_boiling_point_c: f64,
    pub wet_boiling_point_c: f64,
    /// Water the fluid has taken up [% by volume]: 0 fresh (the default),
    /// ~2 after a year in a road car. The boiling point falls linearly
    /// from dry to wet over 0 ..= [`WET_WATER_PERCENT`] [est] and is held
    /// there.
    #[serde(default)]
    pub water_percent: f64,
    /// Vapour that forms in a caliper per kelvin its fluid is over the
    /// boiling point [cm^3/K], up to the caliper's `fluid_cm3`.
    pub vapour_cm3_per_kelvin: f64,
}

impl FluidParams {
    /// The boiling point with the water it has taken up [K].
    pub fn boiling_point(&self) -> f64 {
        let w = (self.water_percent / WET_WATER_PERCENT).clamp(0.0, 1.0);
        self.dry_boiling_point_c + (self.wet_boiling_point_c - self.dry_boiling_point_c) * w + ZERO_CELSIUS
    }

    /// Water fresh fluid has taken up after `months` in the car [% by
    /// volume]: [`WATER_PERCENT_PER_YEAR`], linear.
    pub fn water_after_months(months: f64) -> f64 {
        months.max(0.0) / 12.0 * WATER_PERCENT_PER_YEAR
    }

    fn validate(&self) -> Result<(), String> {
        let checks = [
            (self.dry_boiling_point_c > 0.0 && self.dry_boiling_point_c < 1000.0, "dry_boiling_point_c must be in (0, 1000)"),
            (self.wet_boiling_point_c > 0.0 && self.wet_boiling_point_c <= self.dry_boiling_point_c, "wet_boiling_point_c must be in (0, dry_boiling_point_c]"),
            (self.water_percent >= 0.0, "water_percent must be >= 0"),
            (self.vapour_cm3_per_kelvin > 0.0, "vapour_cm3_per_kelvin must be > 0"),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err(format!("brakes.fluid.{msg}")),
            None => Ok(()),
        }
    }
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
    /// The master cylinder's stroke [mm], and the fluid the axle's sound
    /// circuit takes at full pedal [cm^3] (fluid boil, APE-222).
    #[serde(default)]
    pub master_cylinder_stroke_mm: Option<f64>,
    #[serde(default)]
    pub full_pedal_cm3: Option<f64>,
    /// The caliper body and its fluid (fluid boil, APE-222).
    #[serde(default)]
    pub caliper: Option<CaliperParams>,
}

/// `[brakes.front.caliper]`: a caliper body with the fluid in it.
#[derive(Debug, Clone, Copy, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct CaliperParams {
    /// [J/K]
    pub heat_capacity: f64,
    /// Conduction from the pads through the pistons and backing plates,
    /// the pads new [W/K]; it grows as they wear thin.
    pub to_pad: f64,
    /// To the air, `a + b v^0.8` [W/K].
    pub convection: [f64; 2],
    /// Fluid in the caliper [cm^3]: the most vapour it can hold.
    pub fluid_cm3: f64,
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
    /// Friction material on each new pad [mm] (pad wear, APE-222).
    #[serde(default)]
    pub thickness_mm: Option<f64>,
    /// Friction material each pad loses per megajoule of friction energy
    /// in the brake, against the pads' temperature: [degC, mm/MJ] points,
    /// temperatures increasing; linear between, held beyond the ends.
    #[serde(default)]
    pub wear_mm_per_mj_by_temperature_c: Option<Vec<[f64; 2]>>,
}

/// A corner's brake temperatures [K], and the vapour in its caliper.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BrakeTemperatures {
    pub disc: f64,
    pub pad: f64,
    /// The caliper body and the fluid in it (the pads' without a
    /// `caliper`) [K].
    pub caliper: f64,
    /// Vapour in the caliper's fluid [m^3] (APE-222).
    pub vapour: f64,
}

impl BrakeTemperatures {
    /// Disc, pad and caliper at `t` [K], no vapour.
    pub fn uniform(t: f64) -> Self {
        Self { disc: t, pad: t, caliper: t, vapour: 0.0 }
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
    /// Share of the master cylinder's stroke the pedal takes [-]: longer
    /// as the fluid boils, 1 on the floor (APE-222). Without the
    /// hydraulics in the car file, the pedal (`brake`) itself.
    pub pedal_travel: f64,
    /// Friction material left on the pads after the step [m]; None
    /// without pad wear in the car file.
    pub pad_left: Option<f64>,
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
        Self { max_torque: Some(max_torque), front_bias: Some(front_bias), pedal: None, front: None, rear: None, fluid: None, abs: None }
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
                if self.fluid.is_some() || self.abs.is_some() {
                    return Err("brakes.fluid and brakes.abs need the hardware form ([brakes.pedal], [brakes.front], [brakes.rear])".into());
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
                r.validate().map_err(|e| format!("brakes.rear.{e}"))?;
                if let Some(abs) = &self.abs {
                    abs.validate()?;
                }
                if f.pad.wears() != r.pad.wears() {
                    return Err("brakes: give pad wear (pad.thickness_mm and pad.wear_mm_per_mj_by_temperature_c) on both axles or neither".into());
                }
                match &self.fluid {
                    Some(fluid) if f.boils() && r.boils() => fluid.validate(),
                    Some(_) => Err("brakes.fluid needs each axle's caliper, master_cylinder_stroke_mm and full_pedal_cm3".into()),
                    None if f.caliper.is_some() || r.caliper.is_some() => Err("brakes: a caliper needs [brakes.fluid]".into()),
                    None => Ok(()),
                }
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

    /// The fluid's boiling point [K]; None without `[brakes.fluid]`.
    pub fn boiling_point(&self) -> Option<f64> {
        self.fluid.as_ref().map(FluidParams::boiling_point)
    }

    /// The axle's circuit with `vapour` [m^3] in its two calipers, at
    /// `pedal` (0..=1) as `sensor` measures it: the pedal that reaches the
    /// pads (less once the master cylinder's stroke is used up, or, on a
    /// travel sensor, by the vapour it must sweep first) and the share of
    /// the stroke the pedal takes. Without the hydraulics, the pedal both
    /// ways.
    pub fn hydraulics(&self, front: bool, pedal: f64, vapour: f64, sensor: PedalSensor) -> (f64, f64) {
        let axle = if front { &self.front } else { &self.rear };
        match (self.fluid.as_ref(), axle.as_ref().and_then(AxleBrakeParams::circuit), sensor) {
            (Some(_), Some((swept, full)), PedalSensor::Force) => {
                let travel = ((pedal * full + vapour) / swept).min(1.0);
                (pedal.min(((swept - vapour) / full).max(0.0)), travel)
            }
            (Some(_), Some((swept, full)), PedalSensor::Travel { reserve }) => {
                let displaced = (pedal * (1.0 + reserve.max(0.0)) * full).min(swept);
                (((displaced - vapour) / full).clamp(0.0, 1.0), displaced / swept)
            }
            _ => (pedal, pedal),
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
    /// [K] and `pad_left` [m] of friction material on the pads (infinite
    /// without wear; both ignored by the compact form), and the friction
    /// relative to nominal.
    pub fn torque(&self, pedal: f64, disc: f64, pad_left: f64) -> (f64, f64) {
        match *self {
            AxleBrake::Constant { max_torque, share } => (pedal * max_torque * share, 1.0),
            AxleBrake::Hardware { clamp, axle } => {
                let mut mu = axle.pad.mu(disc);
                // Worn to the backing plate: steel on iron at most.
                if pad_left < BACKING_PLATE_ONSET {
                    let worn = mu.min(BACKING_PLATE_MU);
                    mu = worn + (mu - worn) * (pad_left / BACKING_PLATE_ONSET).max(0.0);
                }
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

    /// The master cylinder's swept volume and the fluid the sound circuit
    /// takes at full pedal [m^3]; None without them.
    fn circuit(&self) -> Option<(f64, f64)> {
        Some((self.master_cylinder_area() * self.master_cylinder_stroke_mm? * 1e-3, self.full_pedal_cm3? * 1e-6))
    }

    /// Whether the axle has what fluid boil needs.
    fn boils(&self) -> bool {
        self.caliper.is_some() && self.circuit().is_some()
    }

    fn validate(&self) -> Result<(), String> {
        let d = &self.disc;
        let p = &self.pad;
        let mu = &p.mu_by_temperature_c;
        if let Some(c) = &self.caliper {
            let checks = [
                (c.heat_capacity > 0.0, "caliper.heat_capacity must be > 0"),
                (c.to_pad >= 0.0, "caliper.to_pad must be >= 0"),
                (c.convection.iter().all(|&x| x >= 0.0), "caliper.convection must be >= 0"),
                (c.fluid_cm3 > 0.0, "caliper.fluid_cm3 must be > 0"),
            ];
            if let Some((_, msg)) = checks.iter().find(|(ok, _)| !ok) {
                return Err((*msg).to_owned());
            }
        }
        if let Some((swept, full)) = self.circuit() {
            if !(full > 0.0 && swept > full) {
                return Err("full_pedal_cm3 must be > 0 and less than the master cylinder's swept volume (bore x master_cylinder_stroke_mm)".into());
            }
        } else if self.master_cylinder_stroke_mm.is_some() || self.full_pedal_cm3.is_some() {
            return Err("give master_cylinder_stroke_mm and full_pedal_cm3 together".into());
        }
        match (p.thickness_mm, &p.wear_mm_per_mj_by_temperature_c) {
            (None, None) => {}
            (Some(t), Some(w)) => {
                let checks = [
                    (t > 0.0 && t < 100.0, "pad.thickness_mm must be in (0, 100)"),
                    (!w.is_empty(), "pad.wear_mm_per_mj_by_temperature_c needs at least one [degC, mm/MJ] point"),
                    (w.windows(2).all(|q| q[1][0] > q[0][0]), "pad.wear_mm_per_mj_by_temperature_c: temperatures must increase"),
                    (w.iter().all(|q| q[1] >= 0.0), "pad.wear_mm_per_mj_by_temperature_c: wear must be >= 0"),
                ];
                if let Some((_, msg)) = checks.iter().find(|(ok, _)| !ok) {
                    return Err((*msg).to_owned());
                }
            }
            _ => return Err("give pad.thickness_mm and pad.wear_mm_per_mj_by_temperature_c together".into()),
        }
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
    /// the pads' window (friction nominal), the caliper where the pads
    /// would hold it at speed ([`WARM_SPEED`], air at 20 degC), no vapour.
    pub fn warm(&self) -> BrakeTemperatures {
        let (lo, hi) = self.pad.window();
        let t = 0.5 * (lo + hi);
        let caliper = self.caliper.map_or(t, |c| {
            let (g, h) = (c.to_pad, c.convection[0] + c.convection[1] * WARM_SPEED.powf(0.8));
            let air = 20.0 + ZERO_CELSIUS;
            if g + h > 0.0 { (g * t + h * air) / (g + h) } else { t }
        });
        BrakeTemperatures { caliper, ..BrakeTemperatures::uniform(t) }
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
    /// corner moving at `speed` [m/s] through `ambient`, `pad_left` [m] of
    /// friction material on the pads (None: as new). Returns the heat
    /// conducted into the hub over the step [W]. The vapour is
    /// [`Self::boil`]'s.
    pub fn step(&self, state: &mut BrakeTemperatures, power: f64, speed: f64, ambient: &Ambient, pad_left: Option<f64>, dt: f64) -> f64 {
        let air = ambient.air;
        let (h_disc, h_pad) = self.convection(speed);
        let power = power.max(0.0);
        let to_pad = self.pad.heat_share * power;
        let rad = self.radiation(state.disc, air);
        let s = state;
        let pad_capacity = self.pad_heat_capacity(pad_left);
        s.disc = relax(s.disc, self.disc.heat_capacity, power - to_pad, &[(self.pad.to_disc, s.pad), (h_disc + rad + self.disc.to_hub, air)], dt);
        match &self.caliper {
            Some(c) => {
                let g = self.caliper_conductance(pad_left);
                s.pad = relax(s.pad, pad_capacity, to_pad, &[(self.pad.to_disc, s.disc), (g, s.caliper), (h_pad, air)], dt);
                let [a, b] = c.convection;
                s.caliper = relax(s.caliper, c.heat_capacity, 0.0, &[(g, s.pad), (a + b * speed.abs().powf(0.8), air)], dt);
            }
            None => {
                s.pad = relax(s.pad, pad_capacity, to_pad, &[(self.pad.to_disc, s.disc), (h_pad, air)], dt);
                s.caliper = s.pad;
            }
        }
        self.disc.to_hub * (s.disc - air)
    }

    /// The pads' heat capacity with `pad_left` [m] of friction material
    /// (None: new) [J/K]: the friction material's share
    /// ([`FRICTION_MATERIAL_HEAT_SHARE`]) goes with it.
    pub fn pad_heat_capacity(&self, pad_left: Option<f64>) -> f64 {
        let c = self.pad.heat_capacity;
        match (self.pad.thickness(), pad_left) {
            (Some(new), Some(left)) => c * (1.0 - FRICTION_MATERIAL_HEAT_SHARE * (1.0 - (left / new).clamp(0.0, 1.0))),
            _ => c,
        }
    }

    /// Conduction from the pads into the caliper with `pad_left` [m] of
    /// friction material (None: new) [W/K]: the friction material and the
    /// backing plate in series, so it climbs as the pads wear.
    pub fn caliper_conductance(&self, pad_left: Option<f64>) -> f64 {
        let Some(c) = &self.caliper else { return 0.0 };
        match (self.pad.thickness_mm, pad_left) {
            (Some(new), Some(left)) => c.to_pad * (new * 1e-3 + BACKING_PLATE) / (left.max(0.0) + BACKING_PLATE),
            _ => c.to_pad,
        }
    }

    /// Advance the vapour in the caliper by `dt` towards what `fluid`
    /// holds at the caliper's temperature: it builds as the fluid boils
    /// ([`BOIL_TAU`]) and condenses as it cools ([`CONDENSE_TAU`]). The
    /// latent heat ([`VAPOUR_LATENT_HEAT`]) comes out of the caliper as it
    /// boils and goes back as it condenses. Nothing without a caliper.
    pub fn boil(&self, state: &mut BrakeTemperatures, fluid: &FluidParams, dt: f64) {
        let Some(c) = &self.caliper else { return };
        let over = state.caliper - fluid.boiling_point();
        let target = (fluid.vapour_cm3_per_kelvin * over).clamp(0.0, c.fluid_cm3) * 1e-6;
        let tau = if target > state.vapour { BOIL_TAU } else { CONDENSE_TAU };
        let vapour = target + (state.vapour - target) * (-dt / tau).exp();
        state.caliper -= (vapour - state.vapour) * VAPOUR_LATENT_HEAT / c.heat_capacity;
        state.vapour = vapour;
    }

    /// Friction material each pad loses over `dt` with `power` [W] through
    /// the brake and the pads at `pad` [K] [m]; 0 without pad wear.
    pub fn wear(&self, power: f64, pad: f64, dt: f64) -> f64 {
        self.pad.wear_rate(pad) * power.max(0.0) * dt
    }

    /// Steady state under constant `power` [W] at `speed` [m/s]: what
    /// [`Self::step`] converges to with new pads (radiation solved
    /// exactly, by bisection on the disc's balance; no vapour).
    pub fn steady_state(&self, power: f64, speed: f64, ambient: &Ambient) -> BrakeTemperatures {
        let air = ambient.air;
        let (h_disc, h_pad) = self.convection(speed);
        // The caliper: in series between the pads and the air.
        let (g_cal, h_cal) = self.caliper.map_or((0.0, 0.0), |c| (c.to_pad, c.convection[0] + c.convection[1] * speed.abs().powf(0.8)));
        let through_caliper = if g_cal + h_cal > 0.0 { g_cal * h_cal / (g_cal + h_cal) } else { 0.0 };
        let h_pad = h_pad + through_caliper;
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
        let pad = pad(disc);
        let caliper = if self.caliper.is_some() && g_cal + h_cal > 0.0 { (g_cal * pad + h_cal * air) / (g_cal + h_cal) } else { pad };
        BrakeTemperatures { disc, pad, caliper, vapour: 0.0 }
    }
}

/// `pts` ([degC, y], temperatures increasing) at `t` [K]: linear between
/// the points, held beyond the ends.
fn by_temperature(pts: &[[f64; 2]], t: f64) -> f64 {
    let c = t - ZERO_CELSIUS;
    match pts.iter().position(|q| q[0] > c) {
        None => pts[pts.len() - 1][1],
        Some(0) => pts[0][1],
        Some(k) => {
            let ([t0, m0], [t1, m1]) = (pts[k - 1], pts[k]);
            m0 + (m1 - m0) * (c - t0) / (t1 - t0)
        }
    }
}

impl PadParams {
    /// Friction coefficient with the disc at `disc` [K].
    pub fn mu(&self, disc: f64) -> f64 {
        by_temperature(&self.mu_by_temperature_c, disc)
    }

    /// Whether the pads wear (both `thickness_mm` and the wear curve).
    pub fn wears(&self) -> bool {
        self.thickness_mm.is_some() && self.wear_mm_per_mj_by_temperature_c.is_some()
    }

    /// Friction material on a new pad [m]; None without pad wear.
    pub fn thickness(&self) -> Option<f64> {
        self.wears().then(|| self.thickness_mm.unwrap_or(0.0) * 1e-3)
    }

    /// Friction material lost per joule through the brake with the pads
    /// at `pad` [K] [m/J]; 0 without pad wear.
    pub fn wear_rate(&self, pad: f64) -> f64 {
        self.wear_mm_per_mj_by_temperature_c.as_deref().filter(|w| !w.is_empty()).map_or(0.0, |w| by_temperature(w, pad) * 1e-9)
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
                thickness_mm: None,
                wear_mm_per_mj_by_temperature_c: None,
            },
            master_cylinder_stroke_mm: None,
            full_pedal_cm3: None,
            caliper: None,
        }
    }

    fn run(a: &AxleBrakeParams, mut s: BrakeTemperatures, power: f64, speed: f64, seconds: f64, dt: f64) -> BrakeTemperatures {
        for _ in 0..(seconds / dt).round() as usize {
            a.step(&mut s, power, speed, &Ambient::default(), None, dt);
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
            a.step(&mut s, 50e3, v, &Ambient::default(), None, 1e-3);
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
        let b = BrakeParams { max_torque: None, front_bias: None, pedal: Some(p), front: Some(axle()), rear: Some(axle()), fluid: None, abs: None };
        b.validate().unwrap();
        // 1050 N on a 5/8 in bore: 53.0 bar; on a 1 5/8 in piston, 7.1 kN
        // a face; x 2 x 0.45 x 0.105 m = 671 N m a wheel.
        let line = b.line_pressure(true).unwrap();
        assert!((line / 1e5 - 53.05).abs() < 0.01, "{line}");
        let t = b.nominal_wheel_torque(true);
        assert!((t - 2.0 * line * axle().piston_area() * 0.45 * 0.105).abs() < 1e-9 && (t - 670.76).abs() < 0.01, "{t}");
        assert_eq!(b.front_bias(), 0.5);
        assert!((b.max_torque() - 4.0 * t).abs() < 1e-9);
        let (half, friction) = b.axle(true).torque(0.5, 20.0 + ZERO_CELSIUS, f64::INFINITY);
        assert!((half - 0.5 * t * 0.37 / 0.45).abs() < 1e-9 && (friction - 0.37 / 0.45).abs() < 1e-12);
        // The compact form: as before, no temperatures.
        let c = BrakeParams::constant(2000.0, 0.6);
        c.validate().unwrap();
        assert_eq!(c.axle(true).torque(0.5, 0.0, f64::INFINITY), (300.0, 1.0));
        assert_eq!(c.axle(false).torque(1.0, 1e4, f64::INFINITY), (400.0, 1.0));
        assert_eq!((c.max_torque(), c.front_bias()), (2000.0, 0.6));
        // A mix is refused, as are bad values.
        assert!(BrakeParams { pedal: Some(p), ..c.clone() }.validate().unwrap_err().contains("not a mix"));
        assert!(BrakeParams::constant(2000.0, 1.2).validate().unwrap_err().contains("front_bias"));
        let mut bad = b.clone();
        bad.rear.as_mut().unwrap().pad.mu_by_temperature_c = vec![[100.0, 0.4], [50.0, 0.4]];
        assert!(bad.validate().unwrap_err().contains("brakes.rear.pad.mu_by_temperature_c"));
    }

    /// The FF1600's axle with its caliper, circuit and pad wear (APE-222).
    fn full_axle() -> AxleBrakeParams {
        let mut a = axle();
        a.pad.thickness_mm = Some(12.0);
        a.pad.wear_mm_per_mj_by_temperature_c = Some(vec![[100.0, 0.04], [300.0, 0.05], [400.0, 0.15], [500.0, 0.5], [600.0, 1.5], [700.0, 4.0]]);
        a.pad.convection = [0.15, 0.06];
        a.master_cylinder_stroke_mm = Some(25.4);
        a.full_pedal_cm3 = Some(2.0);
        a.caliper = Some(CaliperParams { heat_capacity: 300.0, to_pad: 1.5, convection: [0.2, 0.06], fluid_cm3: 10.0 });
        a
    }

    fn fluid() -> FluidParams {
        FluidParams { dry_boiling_point_c: 312.0, wet_boiling_point_c: 216.0, water_percent: 0.0, vapour_cm3_per_kelvin: 0.15 }
    }

    fn full_brakes() -> BrakeParams {
        let p = PedalParams { force: 600.0, ratio: 3.5, balance: 0.5 };
        BrakeParams { max_torque: None, front_bias: None, pedal: Some(p), front: Some(full_axle()), rear: Some(full_axle()), fluid: Some(fluid()), abs: None }
    }

    #[test]
    fn boiling_point_falls_with_water_and_validation_wants_it_all() {
        let mut f = fluid();
        assert!((f.boiling_point() - ZERO_CELSIUS - 312.0).abs() < 1e-9);
        f.water_percent = 0.5 * WET_WATER_PERCENT;
        assert!((f.boiling_point() - ZERO_CELSIUS - 264.0).abs() < 1e-9);
        f.water_percent = 10.0;
        assert!((f.boiling_point() - ZERO_CELSIUS - 216.0).abs() < 1e-9, "held at wet");
        full_brakes().validate().unwrap();
        // A caliper without the fluid, the fluid without a caliper, wear
        // given by half or on one axle, a circuit too big: refused.
        let mut b = full_brakes();
        b.fluid = None;
        assert!(b.validate().unwrap_err().contains("needs [brakes.fluid]"), "{:?}", b.validate());
        let mut b = full_brakes();
        b.rear.as_mut().unwrap().caliper = None;
        assert!(b.validate().unwrap_err().contains("brakes.fluid needs"));
        let mut b = full_brakes();
        b.front.as_mut().unwrap().pad.thickness_mm = None;
        assert!(b.validate().unwrap_err().contains("together"));
        let mut b = full_brakes();
        b.front.as_mut().unwrap().pad.thickness_mm = None;
        b.front.as_mut().unwrap().pad.wear_mm_per_mj_by_temperature_c = None;
        assert!(b.validate().unwrap_err().contains("both axles or neither"));
        let mut b = full_brakes();
        b.front.as_mut().unwrap().full_pedal_cm3 = Some(6.0);
        assert!(b.validate().unwrap_err().contains("swept volume"));
        let mut b = full_brakes();
        b.fluid.as_mut().unwrap().wet_boiling_point_c = 400.0;
        assert!(b.validate().unwrap_err().contains("brakes.fluid.wet_boiling_point_c"));
        let mut c = BrakeParams::constant(2000.0, 0.6);
        c.fluid = Some(fluid());
        assert!(c.validate().unwrap_err().contains("hardware form"));
    }

    /// The pedal goes long as vapour forms, then to the floor; the pressure
    /// is capped only once the stroke is used up.
    #[test]
    fn vapour_lengthens_the_pedal_then_caps_the_pressure() {
        let b = full_brakes();
        let swept = full_axle().master_cylinder_area() * 25.4e-3;
        assert!((swept * 1e6 - 5.027).abs() < 0.001, "{}", swept * 1e6);
        let (pedal, travel) = b.hydraulics(true, 1.0, 0.0, PedalSensor::Force);
        assert_eq!(pedal, 1.0);
        assert!((travel - 2.0e-6 / swept).abs() < 1e-12, "40 % of the stroke: {travel}");
        let (pedal, travel) = b.hydraulics(true, 1.0, 2e-6, PedalSensor::Force);
        assert!(pedal == 1.0 && (travel - 4.0e-6 / swept).abs() < 1e-12, "long but full: {pedal} {travel}");
        let (pedal, travel) = b.hydraulics(true, 1.0, 4e-6, PedalSensor::Force);
        assert!((pedal - (swept - 4e-6) / 2e-6).abs() < 1e-12 && travel == 1.0, "on the floor: {pedal} {travel}");
        assert_eq!(b.hydraulics(true, 0.3, 6e-6, PedalSensor::Force), (0.0, 1.0));
        // Without the fluid modelled: the pedal both ways.
        assert_eq!(BrakeParams::constant(2000.0, 0.6).hydraulics(true, 0.4, 1e-5, PedalSensor::Force), (0.4, 0.4));
    }

    /// Vapour follows the caliper above boiling, up to the caliper's fluid,
    /// and condenses more slowly than it forms.
    #[test]
    fn fluid_boils_and_condenses() {
        let (a, f) = (full_axle(), fluid());
        let mut s = BrakeTemperatures { caliper: f.boiling_point() + 10.0, ..BrakeTemperatures::uniform(400.0) };
        for _ in 0..3000 {
            a.boil(&mut s, &f, 1e-3);
        }
        assert!((s.vapour - 1.5e-6).abs() < 0.01e-6, "{}", s.vapour);
        let mut hot = BrakeTemperatures { caliper: f.boiling_point() + 1000.0, ..s };
        for _ in 0..5000 {
            a.boil(&mut hot, &f, 1e-3);
        }
        assert!((hot.vapour - 10e-6).abs() < 1e-9, "no more than the caliper holds: {}", hot.vapour);
        s.caliper = f.boiling_point() - 1.0;
        a.boil(&mut s, &f, 1.0);
        assert!(s.vapour > 0.8 * 1.5e-6 && s.vapour < 1.5e-6, "condensing over seconds: {}", s.vapour);
        // The same at 360 Hz and 1 kHz (exact steps).
        let mut fast = BrakeTemperatures { caliper: f.boiling_point() + 5.0, ..BrakeTemperatures::uniform(400.0) };
        let mut slow = fast;
        for _ in 0..360 {
            a.boil(&mut slow, &f, 1.0 / 360.0);
        }
        for _ in 0..1000 {
            a.boil(&mut fast, &f, 1e-3);
        }
        assert!((fast.vapour - slow.vapour).abs() < 1e-12, "{fast:?} {slow:?}");
    }

    /// Boiling takes its latent heat from the caliper and condensing gives
    /// it back (APE-238): the caliper's heat plus the vapour's latent heat
    /// is kept, and it is small (hundredths of a kelvin).
    #[test]
    fn boiling_takes_latent_heat_from_the_caliper() {
        let (a, f) = (full_axle(), fluid());
        let c = a.caliper.unwrap().heat_capacity;
        let start = BrakeTemperatures { caliper: f.boiling_point() + 20.0, ..BrakeTemperatures::uniform(400.0) };
        let energy = |s: &BrakeTemperatures| s.caliper * c + s.vapour * VAPOUR_LATENT_HEAT;
        let mut s = start;
        for _ in 0..3000 {
            a.boil(&mut s, &f, 1e-3);
        }
        assert!(s.vapour > 2.9e-6, "{s:?}");
        assert!((energy(&s) - energy(&start)).abs() < 1e-9, "{} vs {}", energy(&s), energy(&start));
        let drop = start.caliper - s.caliper;
        assert!(drop > 0.0 && drop < 0.02, "{drop} K");
        s.caliper = f.boiling_point() - 30.0;
        let before = s;
        for _ in 0..60_000 {
            a.boil(&mut s, &f, 1e-3);
        }
        assert!(s.vapour < 1e-9 && s.caliper > before.caliper, "condensed, the heat back: {s:?}");
        assert!((energy(&s) - energy(&before)).abs() < 1e-9);
    }

    /// A travel-sensing pedal (APE-238): a sound circuit gives full
    /// pressure at 1 / (1 + reserve) of the pedal; vapour takes up the top
    /// of the travel, so the brakes bite later and less at the stop.
    #[test]
    fn travel_pedal_sweeps_the_vapour_before_the_pads() {
        let b = full_brakes();
        let swept = full_axle().master_cylinder_area() * 25.4e-3;
        let travel = PedalSensor::Travel { reserve: 0.25 };
        let (p, t) = b.hydraulics(true, 0.4, 0.0, travel);
        assert!((p - 0.5).abs() < 1e-12 && (t - 0.5 * 2e-6 / swept).abs() < 1e-12, "{p} {t}");
        assert_eq!(b.hydraulics(true, 0.8, 0.0, travel).0, 1.0);
        assert_eq!(b.hydraulics(true, 1.0, 0.0, travel).0, 1.0, "held at full past it");
        // With no reserve and no vapour, as the force sensor.
        let none = PedalSensor::Travel { reserve: 0.0 };
        for x in [0.0, 0.3, 0.7, 1.0] {
            assert_eq!(b.hydraulics(true, x, 0.0, none), b.hydraulics(true, x, 0.0, PedalSensor::Force));
        }
        // 1 cm^3 of vapour: half a sound full pedal swept first.
        let (p, t) = b.hydraulics(true, 0.4, 1e-6, travel);
        assert!(p.abs() < 1e-12 && (t - 1e-6 / swept).abs() < 1e-12, "no bite yet: {p} {t}");
        let (p, _) = b.hydraulics(true, 1.0, 1e-6, travel);
        assert!((p - 0.75).abs() < 1e-12, "less at the stop: {p}");
        // The force sensor still gives it all, the pedal further down.
        let (p, t) = b.hydraulics(true, 1.0, 1e-6, PedalSensor::Force);
        assert!(p == 1.0 && (t - 3e-6 / swept).abs() < 1e-12);
        // Never more than the stroke.
        let (_, t) = b.hydraulics(true, 1.0, 0.0, PedalSensor::Travel { reserve: 5.0 });
        assert_eq!(t, 1.0);
    }

    /// Worn pads keep only their backing's heat capacity (APE-238); the
    /// fluid takes up water with its age.
    #[test]
    fn worn_pads_hold_less_heat_and_old_fluid_boils_lower() {
        let a = full_axle();
        assert_eq!(a.pad_heat_capacity(None), 200.0);
        assert_eq!(a.pad_heat_capacity(Some(12e-3)), 200.0);
        assert!((a.pad_heat_capacity(Some(6e-3)) - 150.0).abs() < 1e-9);
        assert!((a.pad_heat_capacity(Some(0.0)) - 100.0).abs() < 1e-9);
        assert_eq!(axle().pad_heat_capacity(Some(0.0)), 200.0, "no wear modelled: as given");
        // The same stop heats worn pads more.
        let mut worn = BrakeTemperatures::uniform(300.0);
        let mut new = worn;
        for _ in 0..2000 {
            a.step(&mut worn, 50e3, 20.0, &Ambient::default(), Some(1e-3), 1e-3);
            a.step(&mut new, 50e3, 20.0, &Ambient::default(), Some(12e-3), 1e-3);
        }
        assert!(worn.pad > new.pad + 5.0, "{worn:?} vs {new:?}");
        assert_eq!(FluidParams::water_after_months(0.0), 0.0);
        assert!((FluidParams::water_after_months(6.0) - 1.0).abs() < 1e-12);
        let mut f = fluid();
        f.water_percent = FluidParams::water_after_months(12.0);
        assert!((f.boiling_point() - ZERO_CELSIUS - (312.0 - 96.0 * 2.0 / 3.7)).abs() < 1e-9);
        f.water_percent = FluidParams::water_after_months(36.0);
        assert!((f.boiling_point() - ZERO_CELSIUS - 216.0).abs() < 1e-9, "wet and held");
    }

    /// The caliper settles between the pads and the air; worn pads conduct
    /// more into it; the steady state matches the stepping.
    #[test]
    fn caliper_heats_from_the_pads_and_more_through_worn_ones() {
        let a = full_axle();
        let amb = Ambient::default();
        let exact = a.steady_state(3000.0, 30.0, &amb);
        let s = run(&a, BrakeTemperatures::uniform(amb.air), 3000.0, 30.0, 3000.0, 1e-3);
        assert!((s.disc - exact.disc).abs() < 0.01 && (s.pad - exact.pad).abs() < 0.01 && (s.caliper - exact.caliper).abs() < 0.01, "{s:?} vs {exact:?}");
        assert!(exact.pad > exact.caliper && exact.caliper > amb.air + 20.0, "{exact:?}");
        assert!((a.caliper_conductance(Some(12e-3)) - 1.5).abs() < 1e-12 && (a.caliper_conductance(None) - 1.5).abs() < 1e-12);
        assert!((a.caliper_conductance(Some(2e-3)) - 1.5 * 15.0 / 5.0).abs() < 1e-9);
        let mut worn = BrakeTemperatures::uniform(amb.air);
        let mut fresh = worn;
        for _ in 0..600_000 {
            a.step(&mut worn, 3000.0, 30.0, &amb, Some(2e-3), 1e-3);
            a.step(&mut fresh, 3000.0, 30.0, &amb, Some(12e-3), 1e-3);
        }
        assert!(worn.caliper > fresh.caliper + 30.0, "{worn:?} vs {fresh:?}");
        // Warm: the caliper where the pads would hold it at speed.
        let w = a.warm();
        assert!(w.caliper > amb.air + 50.0 && w.caliper < w.pad, "{w:?}");
    }

    /// Wear follows the energy, faster as the pads heat; a pad worn to the
    /// backing plate grips as steel on iron.
    #[test]
    fn pads_wear_with_energy_and_temperature() {
        let a = full_axle();
        let at = |c: f64| a.wear(1e6, c + ZERO_CELSIUS, 1.0);
        assert!((at(200.0) - 0.045e-3).abs() < 1e-12, "{}", at(200.0));
        assert!((at(550.0) - 1.0e-3).abs() < 1e-12);
        assert!(at(600.0) > 20.0 * at(300.0));
        assert_eq!(a.wear(-5.0, 900.0, 1.0), 0.0);
        assert_eq!(axle().wear(1e6, 900.0, 1.0), 0.0, "no wear without its curve");
        assert_eq!(full_axle().pad.thickness(), Some(12e-3));
        let b = full_brakes();
        let warm = a.warm().disc;
        let (new, f_new) = b.axle(true).torque(1.0, warm, 12e-3);
        assert_eq!((new, f_new), b.axle(true).torque(1.0, warm, f64::INFINITY));
        let (half, _) = b.axle(true).torque(1.0, warm, 0.25e-3);
        let (gone, f_gone) = b.axle(true).torque(1.0, warm, 0.0);
        assert!((f_gone - BACKING_PLATE_MU / 0.45).abs() < 1e-12 && (gone / new - BACKING_PLATE_MU / 0.45).abs() < 1e-12, "{f_gone}");
        assert!((half - 0.5 * (new + gone)).abs() < 1e-9);
    }
}
