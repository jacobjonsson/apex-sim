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
//! and the rolling resistance are Coulomb friction, applied as an implicit
//! clamp: if they can stop the wheel within this step, the wheel is held at
//! exactly zero (so a tire at rest needs `Crr Fz R` to start rolling). That gives
//! clean lock-up and a chatter-free held wheel at any step size.
//!
//! # Temperatures
//!
//! Each wheel carries its tire's lumped temperatures (`apex_tire::thermal`):
//! the contact patch's friction power (`|Fx Vsx| + |Fy Vy|`, true slip
//! velocities, so a burnout heats the tire too) and the rolling-hysteresis
//! power heat it, the air and road cool it. The surface temperature and the
//! gas pressure scale the grip (MF lambda_mu, on top of the surface's) from
//! the state at the start of the step.
//!
//! The update is semi-implicit: deflection and forces from the current
//! state, then spin from those forces. The fastest mode (spin inertia on the
//! carcass spring, ~30 Hz for a 13" wheel) is stable well below 360 Hz.
//!
//! # Brush model
//!
//! With [`TireModel::Brush`] (tires with a `[brush]` section) the carcass
//! deflection and Magic Formula above are replaced by `apex_tire::brush`: a
//! discretised brush on the same carcass springs, with the low-speed
//! dampers above as carcass damping. Its transient comes from the brush
//! and carcass themselves (relaxation length 2a/3 + C/k), and at standstill
//! the bristles hold the car by static friction, so no slip caps are needed.
//! Bore torque and temperatures are shared with the MF path.
//!
//! A brush with a rubber friction law (`[brush.friction]`, APE-168) takes
//! the surface temperature itself (the reference temperature with the
//! thermal grip off) and so drops the thermal window from its grip factor
//! (only the pressure factor stays); its slip heat is |Fx Vsx| + |Fy Vy| as
//! for the MF (the bristles are elastic: what the slip does not store in
//! them is friction at the road), and the road cools the tread through the
//! adhering part of the patch.

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

use apex_core::surface::SurfaceProperties;
use apex_tire::{Ambient, BrushInput, BrushState, Carcass, HeatFlows, HeatInput, ThermalState, Tire, TireForces, TireInput};
use serde::Deserialize;
use std::f64::consts::PI;
use std::fmt;
use std::str::FromStr;

/// Transient slip caps at speed: far past the force peak, where the contact
/// patch is fully sliding. The carcass deflection stops there, but the force
/// keeps following the wheel: while the cap holds (the patch slides) and the
/// wheel is moving, the force is evaluated at the true slip ratio, up to
/// `MAX_FORCE_SLIP_RATIO`. Evaluating at the cap instead overstated deep
/// wheelspin: with the rear placeholder tire at 1700 N, Fx is 1647 N at
/// kappa 1.5 but 1490 N at 10 (first gear at the limiter, 2 m/s) and 1461 N
/// fully sliding.
const MAX_SLIP_RATIO: f64 = 1.5;
/// Beyond this the MF longitudinal force is within ~0.5 % of its sliding
/// limit; also keeps the combined-slip weighting finite.
const MAX_FORCE_SLIP_RATIO: f64 = 50.0;
const MAX_SLIP_ANGLE: f64 = 80.0 * PI / 180.0;

/// At standstill nothing relaxes the carcass, so its deflection must be
/// limited by friction instead: past full sliding the patch slips rather than
/// deflecting further. Brush theory puts full sliding at 3 x (peak force /
/// carcass stiffness). Without this, a low-speed spin wound the carcass up by
/// metres and released it seconds later as a jolt (seen on hardware).
const STANDSTILL_SLIDING_FACTOR: f64 = 3.0;

/// Time constant smoothing the contact-patch twist rate [s].
const TWIST_RATE_FILTER: f64 = 0.005;

/// Speed [m/s] below which the brush model's reported (kinematic) slip is
/// taken relative to this instead of the wheel speed, so it stays finite at
/// standstill. Reporting only: the brush itself works on slip velocities.
const BRUSH_SLIP_SPEED_FLOOR: f64 = 1.0;

/// Which force model a wheel's tire runs on.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum TireModel {
    /// Magic Formula 5.2 on the carcass-deflection transient (the default).
    #[default]
    MagicFormula,
    /// Discretised brush on a flexible carcass (`apex_tire::brush`); needs a
    /// `[brush]` section in the tire file.
    Brush,
}

impl FromStr for TireModel {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, String> {
        match s {
            "mf" | "magic-formula" => Ok(Self::MagicFormula),
            "brush" => Ok(Self::Brush),
            _ => Err(format!("tire model {s:?}: expected mf or brush")),
        }
    }
}

impl fmt::Display for TireModel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::MagicFormula => "mf",
            Self::Brush => "brush",
        })
    }
}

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
#[derive(Debug, Clone, Copy, PartialEq)]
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
    /// Rotation rate of the wheel heading about the vertical [rad/s]: body
    /// yaw rate plus steering rate. Twists the contact patch (bore torque).
    pub yaw_rate: f64,
    /// The ground under the tire.
    pub surface: SurfaceProperties,
}

impl Default for WheelInput {
    fn default() -> Self {
        Self {
            fz: 0.0,
            vx: 0.0,
            vy: 0.0,
            camber: 0.0,
            drive_torque: 0.0,
            brake_torque: 0.0,
            yaw_rate: 0.0,
            surface: SurfaceProperties::ASPHALT,
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct WheelOutput {
    /// Contact-patch forces on the vehicle, wheel frame.
    pub forces: TireForces,
    /// Slip ratio fed to the force model: the transient kappa', or the true
    /// slip ratio while the patch slides past the cap.
    pub slip_ratio: f64,
    /// Transient slip angle alpha' fed to the force model [rad].
    pub slip_angle: f64,
    pub loaded_radius: f64,
    pub effective_radius: f64,
    /// Contact-patch twist moment included in `forces.mz` [N m].
    pub bore_torque: f64,
    /// Rolling-resistance coefficient this step: tire plus surface [-].
    pub rolling_resistance: f64,
    /// Grip factor from tire temperature and pressure this step [-]
    /// (1 with the thermal model off).
    pub thermal_grip: f64,
    /// Contact-patch friction power |Fx Vsx| + |Fy Vy| [W] (part of it heats
    /// the tire).
    pub slip_power: f64,
    /// Where the tire's heat went this step [W] (logs and heat budgets).
    pub heat: HeatFlows,
}

/// Wheels' state as columns, one lane per wheel (APE-393): their spin,
/// carcass and patch twist, their tires' temperatures, and the force model
/// each runs. The car has four lanes [FL, FR, RL, RR]; a rig's lone wheel
/// ([`crate::quarter_car::Wheel`]) has one. Plain fixed-size data
/// (APE-392): each call borrows the lane's tire and [`WheelParams`] from
/// whoever steps it.
///
/// The physics is written per lane (`i`), scalar, transcendentals and all;
/// the car's stages run it over the four lanes in wheel order. Where a
/// stage is plain arithmetic ([`Self::spin`]) it is written over the
/// lanes at once.
#[derive(Debug, Clone, Copy)]
pub struct Wheels<const N: usize> {
    /// Spin rate [rad/s], positive = forward rolling.
    omega: [f64; N],
    /// Longitudinal carcass deflection [m].
    deflection_x: [f64; N],
    /// Lateral carcass deflection [m].
    deflection_y: [f64; N],
    /// Contact-patch twist relative to the rim [rad].
    twist: [f64; N],
    /// Low-passed twist rate for the patch damper [rad/s].
    twist_rate: [f64; N],
    /// Tire temperatures [K].
    thermal: [ThermalState; N],
    /// Air and road temperature the tire exchanges heat with.
    ambient: [Ambient; N],
    /// Whether temperature and pressure change the grip.
    thermal_grip: [bool; N],
    model: [TireModel; N],
    /// Bristle and carcass deflections (brush model only).
    brush: [BrushState; N],
}

impl<const N: usize> Wheels<N> {
    /// Wheels at rest with their tires warm (`Thermal::warm`: grip factor
    /// 1), lane `i` on `tires[i]`.
    pub fn new(tires: [&Tire; N]) -> Self {
        Self {
            omega: [0.0; N],
            deflection_x: [0.0; N],
            deflection_y: [0.0; N],
            twist: [0.0; N],
            twist_rate: [0.0; N],
            thermal: tires.map(|t| t.thermal.warm()),
            ambient: [Ambient::default(); N],
            thermal_grip: [true; N],
            model: [TireModel::MagicFormula; N],
            brush: [BrushState::default(); N],
        }
    }

    pub fn tire_model(&self, i: usize) -> TireModel {
        self.model[i]
    }

    /// Switch lane `i`'s force model. The brush needs a `[brush]` section
    /// in the tire file. The transient state starts relaxed.
    pub fn set_tire_model(&mut self, i: usize, tire: &Tire, model: TireModel) -> Result<(), String> {
        if model == TireModel::Brush && tire.brush.is_none() {
            return Err("the tire file has no [brush] section".into());
        }
        self.model[i] = model;
        self.deflection_x[i] = 0.0;
        self.deflection_y[i] = 0.0;
        self.brush[i].reset();
        Ok(())
    }

    /// Bristle and carcass deflections of the brush model.
    pub fn brush_state(&self, i: usize) -> &BrushState {
        &self.brush[i]
    }

    /// Tire temperatures [K].
    pub fn thermal(&self, i: usize) -> &ThermalState {
        &self.thermal[i]
    }

    pub fn set_thermal(&mut self, i: usize, state: ThermalState) {
        self.thermal[i] = state;
    }

    pub fn ambient(&self, i: usize) -> &Ambient {
        &self.ambient[i]
    }

    pub fn set_ambient(&mut self, i: usize, ambient: Ambient) {
        self.ambient[i] = ambient;
    }

    /// Whether temperature and pressure scale the grip (default on). The
    /// temperatures are tracked either way.
    pub fn set_thermal_grip(&mut self, i: usize, on: bool) {
        self.thermal_grip[i] = on;
    }

    pub fn thermal_grip_enabled(&self, i: usize) -> bool {
        self.thermal_grip[i]
    }

    /// Gauge inflation pressure of lane `i`'s `tire` [Pa].
    pub fn pressure(&self, i: usize, tire: &Tire) -> f64 {
        tire.thermal.pressure(self.thermal[i].gas)
    }

    /// Grip factor from temperature and pressure [-] (1 when switched off).
    /// A brush with a friction law gets its temperature dependence from the
    /// law itself: for it this is the pressure factor times the law's
    /// friction relative to its reference temperature
    /// (`FrictionLaw::temperature_grip`), for telemetry and the bore torque;
    /// its forces take only the pressure factor ([`Self::applied_grip`]).
    pub fn thermal_grip(&self, i: usize, tire: &Tire) -> f64 {
        if !self.thermal_grip[i] {
            return 1.0;
        }
        let th = &tire.thermal;
        match self.friction_law(i, tire) {
            Some(brush) => {
                let law = brush.friction.expect("checked");
                th.pressure_grip_of(&self.thermal[i]) * law.temperature_grip(self.thermal[i].surface, 0.5 * (brush.friction_x + brush.friction_y))
            }
            None => th.grip(&self.thermal[i]),
        }
    }

    /// The grip factor the force model applies on top of the surface's [-]:
    /// [`Self::thermal_grip`], or its pressure part alone for a brush with a
    /// friction law (which takes the temperature itself).
    fn applied_grip(&self, i: usize, tire: &Tire, thermal_grip: f64) -> f64 {
        if self.thermal_grip[i] && self.friction_law(i, tire).is_some() { tire.thermal.pressure_grip_of(&self.thermal[i]) } else { thermal_grip }
    }

    /// The brush, when lane `i`'s forces come from a brush with a friction
    /// law.
    fn friction_law<'t>(&self, i: usize, tire: &'t Tire) -> Option<&'t apex_tire::Brush> {
        tire.brush.as_ref().filter(|b| self.model[i] == TireModel::Brush && b.friction.is_some())
    }

    pub fn omega(&self, i: usize) -> f64 {
        self.omega[i]
    }

    /// Every lane's spin rate [rad/s].
    pub fn omegas(&self) -> [f64; N] {
        self.omega
    }

    pub fn set_omega(&mut self, i: usize, omega: f64) {
        self.omega[i] = omega;
    }

    /// Set lane `i` free-rolling at `vx` under load `fz` with a relaxed
    /// carcass.
    pub fn set_rolling(&mut self, i: usize, tire: &Tire, vx: f64, fz: f64) {
        self.omega[i] = vx / tire.effective_rolling_radius(fz);
        self.deflection_x[i] = 0.0;
        self.deflection_y[i] = 0.0;
        self.twist[i] = 0.0;
        self.twist_rate[i] = 0.0;
        self.brush[i].reset();
    }

    /// Contact phase, then the heat (see [`Self::contact`] and
    /// [`Self::heat`]). Does not change the spin rate (see
    /// [`Self::integrate_spin`]).
    pub fn update_contact(&mut self, i: usize, tire: &Tire, params: &WheelParams, input: &WheelInput, dt: f64) -> WheelOutput {
        let (mut out, heat) = self.contact(i, tire, params, input, dt);
        out.heat = self.heat(i, tire, &heat, dt);
        out
    }

    /// Lane `i`'s contact: carcass deflection, slip, tire forces and bore
    /// torque; and the heat they make, for [`Self::heat`]. Does not change
    /// the spin rate or the temperatures.
    pub fn contact(&mut self, i: usize, tire: &Tire, params: &WheelParams, input: &WheelInput, dt: f64) -> (WheelOutput, HeatInput) {
        apex_core::profile_scope!("tire contact");
        let fz = input.fz.max(0.0);
        let r_loaded = tire.loaded_radius(fz);
        let r_eff = tire.effective_rolling_radius(fz);
        let speed = input.vx.abs();
        let slip_velocity_x = self.omega[i] * r_eff - input.vx;

        let thermal_grip = self.thermal_grip(i, tire);
        let grip = input.surface.grip * self.applied_grip(i, tire, thermal_grip);
        let mut out = WheelOutput {
            loaded_radius: r_loaded,
            effective_radius: r_eff,
            rolling_resistance: tire.structure.rolling_resistance_at(speed) + input.surface.rolling_resistance,
            thermal_grip,
            ..Default::default()
        };

        // Road contact, when the brush's friction law gives it.
        let mut road_contact = None;
        if fz > 0.0 {
            out.forces = match self.model[i] {
                TireModel::MagicFormula => self.magic_formula_contact(i, tire, params, input, fz, slip_velocity_x, grip, dt, &mut out),
                TireModel::Brush => {
                    let (forces, contact) = self.brush_contact(i, tire, params, input, fz, slip_velocity_x, grip, dt, &mut out);
                    road_contact = contact;
                    forces
                }
            };
            out.bore_torque = self.patch_twist(i, tire, input, fz, input.surface.grip * thermal_grip, dt);
            out.forces.mz += out.bore_torque;
        } else {
            // Airborne: the carcass springs back, no contact forces.
            self.deflection_x[i] = 0.0;
            self.deflection_y[i] = 0.0;
            self.twist[i] = 0.0;
            self.twist_rate[i] = 0.0;
            self.brush[i].reset();
        }

        // Heat: friction in the patch and hysteresis in the carcass (the
        // tire's own rolling resistance; a soft surface's extra drag works
        // the ground, not the tire). The slip power for both models: the
        // brush's bristles are elastic, so what the slip puts into them and
        // they don't store is friction at the road (APE-208).
        let work = (out.forces.fx * slip_velocity_x).abs() + (out.forces.fy * input.vy).abs();
        out.slip_power = work;
        // The carcass's rolling loss works on the horizontal forces too
        // (APE-383): the tire's coefficient grows by their share, so the
        // drag on the spin carries the heat it makes.
        let crr = tire.structure.rolling_resistance_at(speed);
        let hysteresis_load = tire.structure.hysteresis_load(out.forces.fx, out.forces.fy, fz, speed);
        if fz > 0.0 {
            out.rolling_resistance += crr * (hysteresis_load / fz - 1.0);
        }
        let heat = HeatInput {
            slip_power: work,
            rolling_power: crr * hysteresis_load * speed,
            speed,
            fz,
            nominal_load: tire.mf.nominal_load,
            road_contact,
        };
        (out, heat)
    }

    /// Lane `i`'s tire temperatures over the step: heated by what
    /// [`Self::contact`] gave, cooled by the air, the road and the rim.
    /// Where the heat went [W].
    pub fn heat(&mut self, i: usize, tire: &Tire, heat: &HeatInput, dt: f64) -> HeatFlows {
        tire.thermal.step(&mut self.thermal[i], heat, &self.ambient[i], dt)
    }

    /// Magic Formula on the carcass-deflection transient (module docs).
    #[allow(clippy::too_many_arguments)]
    fn magic_formula_contact(&mut self, i: usize, tire: &Tire, p: &WheelParams, input: &WheelInput, fz: f64, slip_velocity_x: f64, grip: f64, dt: f64, out: &mut WheelOutput) -> TireForces {
        let speed = input.vx.abs();
        let sigma_x = tire.relaxation_length_x(fz);
        let sigma_y = tire.relaxation_length_y(fz, input.camber);
        let (ux0, uy0) = (self.deflection_x[i], self.deflection_y[i]);
        let peak_x = tire.mf.peak_longitudinal(fz, input.camber) * grip;
        let peak_y = tire.mf.peak_lateral(fz, input.camber) * grip;
        let w = low_speed_weight(speed, p.low_speed_threshold);
        // Past the caps the contact patch is sliding: the carcass can't
        // wind up further, so it can't unwind later either. At speed the
        // caps are wide (rolling relaxes the carcass in milliseconds); at
        // standstill they shrink to the friction limit.
        let s = &tire.structure;
        let blend = |moving: f64, still: f64| moving * (1.0 - w) + still * w;
        let cap_x = blend(MAX_SLIP_RATIO * sigma_x, STANDSTILL_SLIDING_FACTOR * peak_x / s.longitudinal_carcass_stiffness);
        let cap_y = blend(MAX_SLIP_ANGLE.tan() * sigma_y, STANDSTILL_SLIDING_FACTOR * peak_y / s.lateral_carcass_stiffness);
        let ux_free = relax(ux0, slip_velocity_x, speed / sigma_x, dt);
        let uy_free = relax(uy0, -input.vy, speed / sigma_y, dt);
        self.deflection_x[i] = ux_free.clamp(-cap_x, cap_x);
        self.deflection_y[i] = uy_free.clamp(-cap_y, cap_y);
        // Elastic carcass speed for the damper: zero while the patch slides
        // (clamped), so cap changes never masquerade as carcass motion.
        let elastic_rate = |free: f64, clamped: f64, before: f64| if free == clamped { (clamped - before) / dt } else { 0.0 };
        let rate_x = elastic_rate(ux_free, self.deflection_x[i], ux0);
        let rate_y = elastic_rate(uy_free, self.deflection_y[i], uy0);

        out.slip_ratio = self.deflection_x[i] / sigma_x;
        if ux_free != self.deflection_x[i] {
            // Sliding at the cap: follow the true slip (see
            // MAX_SLIP_RATIO), faded out towards standstill where it is
            // singular and the friction cap rules.
            let true_slip = (slip_velocity_x / speed.max(1e-3)).abs().min(MAX_FORCE_SLIP_RATIO);
            let extra = (true_slip - out.slip_ratio.abs()).max(0.0) * (1.0 - w);
            out.slip_ratio += extra * out.slip_ratio.signum();
        }
        out.slip_angle = (self.deflection_y[i] / sigma_y).atan();
        let mut f = tire.mf.forces(&TireInput { fz, slip_angle: out.slip_angle, slip_ratio: out.slip_ratio, camber: input.camber, grip });

        // Carcass damping acts on the deflection *rate* (a damper in
        // parallel with the carcass spring): it vanishes once the patch
        // slides, and can never push past the friction limit.
        f.fx += p.low_speed_damping_x * rate_x * w;
        f.fy += p.low_speed_damping_y * rate_y * w;
        f.fx = f.fx.clamp(-peak_x, peak_x);
        f.fy = f.fy.clamp(-peak_y, peak_y);
        f
    }

    /// Brush on the carcass springs (`apex_tire::brush`), with the low-speed
    /// dampers as carcass damping. Reports kinematic slip. With a friction
    /// law also returns the road contact relative to the nominal patch
    /// (adhering share times patch length) for the heat.
    #[allow(clippy::too_many_arguments)]
    fn brush_contact(&mut self, i: usize, tire: &Tire, p: &WheelParams, input: &WheelInput, fz: f64, slip_velocity_x: f64, grip: f64, dt: f64, out: &mut WheelOutput) -> (TireForces, Option<f64>) {
        let brush = tire.brush.as_ref().expect("set_tire_model checks for [brush]");
        let w = low_speed_weight(input.vx.abs(), p.low_speed_threshold);
        let s = &tire.structure;
        let carcass = Carcass {
            stiffness_x: s.longitudinal_carcass_stiffness,
            stiffness_y: s.lateral_carcass_stiffness,
            damping_x: p.low_speed_damping_x * w,
            damping_y: p.low_speed_damping_y * w,
        };
        let reference = input.vx.abs().max(BRUSH_SLIP_SPEED_FLOOR);
        out.slip_ratio = slip_velocity_x / reference;
        out.slip_angle = (-input.vy).atan2(reference);
        let half_length = tire.brush_half_length(fz);
        let temperature = match brush.friction {
            Some(law) if !self.thermal_grip[i] => law.reference_temperature(),
            _ => self.thermal[i].surface,
        };
        let brush_input = BrushInput {
            fz,
            half_length,
            rolling_speed: self.omega[i] * out.effective_radius,
            slip_velocity_x,
            lateral_velocity: input.vy,
            grip,
            temperature,
            carcass,
            camber: input.camber,
            radius: tire.mf.unloaded_radius,
        };
        let o = brush.step(&mut self.brush[i], &brush_input, dt);
        let contact = brush.friction.map(|_| (1.0 - o.sliding) * half_length / tire.brush_half_length(tire.mf.nominal_load));
        (o.forces, contact)
    }

    /// Bore torque: turning the wheel against the ground twists the contact
    /// patch, a damped torsional spring up to the friction limit, after
    /// which the patch rotates on the spot. Rolling relaxes the twist within
    /// a few cm (see `Tire::twist_relaxation_length`), so it is the weight
    /// of parking-speed steering and fades once moving.
    fn patch_twist(&mut self, i: usize, tire: &Tire, input: &WheelInput, fz: f64, grip: f64, dt: f64) -> f64 {
        let s = &tire.structure;
        let twist0 = self.twist[i];
        let max_bore = tire.max_bore_torque(fz, input.camber) * grip;
        let max_twist = max_bore / s.torsional_stiffness;
        let twist_relaxation = input.vx.abs() / tire.twist_relaxation_length(fz, input.camber);
        self.twist[i] = relax(twist0, input.yaw_rate, twist_relaxation, dt).clamp(-max_twist, max_twist);
        // The rate comes from differencing a quantised wheel position at
        // 1 kHz: smooth it (5 ms) so the damper doesn't add grain.
        let raw_rate = (self.twist[i] - twist0) / dt;
        self.twist_rate[i] += (raw_rate - self.twist_rate[i]) * (1.0 - (-dt / TWIST_RATE_FILTER).exp());
        -(s.torsional_stiffness * self.twist[i] + s.torsional_damping * self.twist_rate[i]).clamp(-max_bore, max_bore)
    }

    /// Torque the road puts against forward spin [N m], given this step's
    /// contact output. The drivetrain needs it to solve the coupled
    /// driveline before the wheel integrates. Rolling resistance is not in
    /// it: like the brake it is Coulomb friction on the spin
    /// ([`Self::integrate_spin`]).
    pub fn load_torque(out: &WheelOutput) -> f64 {
        out.forces.fx * out.loaded_radius
    }

    /// Rolling-resistance torque [N m]: `Crr Fz R`, against the spin.
    pub fn rolling_torque(out: &WheelOutput, fz: f64) -> f64 {
        out.rolling_resistance * fz.max(0.0) * out.loaded_radius
    }

    /// Spin dynamics of the lanes in `lanes`, the others untouched:
    /// `I domega/dt = drive - load`, with the brake and the rolling
    /// resistance as an implicit Coulomb clamp (holds a wheel at exactly
    /// zero when they can). Rolling resistance is the same torque at any
    /// speed, so a tire at rest needs it to start rolling (break-away,
    /// APE-227); before, it faded out at a standstill and a parked car
    /// crept on any leftover carcass wind-up.
    ///
    /// Returns each lane's friction power in the brake over the step [W]:
    /// its share of the spin energy the clamp took, `I (omega_free^2 -
    /// omega^2) / (2 dt)` (zero on a wheel already held, whose brake does
    /// not slip). Plain arithmetic over the lanes, no early exits. On the
    /// x86-64 baseline (SSE2) the compiler unrolls the four lanes but keeps
    /// them scalar (APE-393: `mulsd`, `divsd`; no packed ops).
    #[allow(clippy::too_many_arguments)]
    pub fn spin(&mut self, lanes: [bool; N], inertia: [f64; N], out: &[WheelOutput; N], fz: [f64; N], drive_torque: [f64; N], brake_torque: [f64; N], dt: f64) -> [f64; N] {
        apex_core::profile_scope!("wheel spin");
        let mut power = [0.0; N];
        for i in 0..N {
            let free_torque = drive_torque[i] - Self::load_torque(&out[i]);
            let omega_free = self.omega[i] + free_torque * dt / inertia[i];
            let brake = brake_torque[i].max(0.0);
            let friction = brake + Self::rolling_torque(&out[i], fz[i]);
            let friction_dw = friction * dt / inertia[i];
            let omega = if omega_free.abs() <= friction_dw { 0.0 } else { omega_free - friction_dw * omega_free.signum() };
            let taken = 0.5 * inertia[i] * (omega_free * omega_free - omega * omega) / dt;
            if lanes[i] {
                self.omega[i] = omega;
                power[i] = if friction > 0.0 { taken * brake / friction } else { 0.0 };
            }
        }
        power
    }

    /// [`Self::spin`] for lane `i` alone; returns its brake's power [W].
    #[allow(clippy::too_many_arguments)]
    pub fn integrate_spin(&mut self, i: usize, inertia: f64, out: &WheelOutput, fz: f64, drive_torque: f64, brake_torque: f64, dt: f64) -> f64 {
        let free_torque = drive_torque - Self::load_torque(out);
        let omega_free = self.omega[i] + free_torque * dt / inertia;
        let brake = brake_torque.max(0.0);
        let friction = brake + Self::rolling_torque(out, fz);
        let friction_dw = friction * dt / inertia;
        self.omega[i] = if omega_free.abs() <= friction_dw { 0.0 } else { omega_free - friction_dw * omega_free.signum() };
        let taken = 0.5 * inertia * (omega_free * omega_free - self.omega[i] * self.omega[i]) / dt;
        if friction > 0.0 { taken * brake / friction } else { 0.0 }
    }

    /// Contact then spin, for lane `i` with no driveline coupling.
    pub fn step(&mut self, i: usize, tire: &Tire, params: &WheelParams, input: &WheelInput, dt: f64) -> WheelOutput {
        let out = self.update_contact(i, tire, params, input, dt);
        self.integrate_spin(i, params.inertia, &out, input.fz, input.drive_torque, input.brake_torque, dt);
        out
    }

    /// Lane `i` as `{:?}` printed a wheel when it owned its tire (before
    /// APE-392): what `Car::state_digest` hashes, so a replay recorded then
    /// still checks.
    pub(crate) fn legacy_debug<'a>(&'a self, i: usize, tire: &'a Tire, params: &'a WheelParams) -> impl fmt::Debug + 'a {
        #[derive(Debug)]
        #[allow(dead_code)] // read by Debug alone
        struct Wheel<'a> {
            tire: &'a Tire,
            params: &'a WheelParams,
            omega: f64,
            deflection_x: f64,
            deflection_y: f64,
            twist: f64,
            twist_rate: f64,
            thermal: ThermalState,
            ambient: Ambient,
            thermal_grip: bool,
            model: TireModel,
            brush: &'a BrushState,
        }
        Wheel {
            tire,
            params,
            omega: self.omega[i],
            deflection_x: self.deflection_x[i],
            deflection_y: self.deflection_y[i],
            twist: self.twist[i],
            twist_rate: self.twist_rate[i],
            thermal: self.thermal[i],
            ambient: self.ambient[i],
            thermal_grip: self.thermal_grip[i],
            model: self.model[i],
            brush: &self.brush[i],
        }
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
#[allow(clippy::disallowed_types)]
mod tests {
    use super::*;
    use crate::quarter_car::{QuarterCar, Wheel};
    use std::sync::Arc;

    const TIRE: &str = include_str!("../../../data/tires/ff1600_front_placeholder.toml");
    const WHEEL: &str = include_str!("../../../data/wheels/ff1600_front_placeholder.toml");
    const CORNER_MASS: f64 = 140.0; // kg, FF1600 with driver / 4

    /// The slip mechanics tests compare against the isothermal Magic
    /// Formula: a locked or spinning tire heats fast (seconds), which is
    /// tested on its own below.
    fn car(vx: f64) -> QuarterCar {
        QuarterCar::new(bare_wheel(), CORNER_MASS, vx)
    }

    fn bare_wheel() -> Wheel {
        let mut w = thermal_wheel();
        w.set_thermal_grip(false);
        w
    }

    fn thermal_wheel() -> Wheel {
        let tire = Arc::new(Tire::from_toml_str(TIRE).unwrap());
        Wheel::new(tire, WheelParams::from_toml_str(WHEEL).unwrap())
    }

    /// Steady cornering: the slip power is |Fy vy| (free rolling, no Fx
    /// slip), a cold tire warms and grips more, and the grip it gains is the
    /// thermal model's factor.
    #[test]
    fn cornering_warms_a_cold_tire() {
        let mut w = thermal_wheel();
        let amb = w.ambient().air;
        w.set_thermal(apex_tire::ThermalState::uniform(amb));
        let (fz, vx) = (1500.0, 25.0);
        w.set_rolling(vx, fz);
        let vy = -vx * 4f64.to_radians().tan();
        let input = WheelInput { fz, vx, vy, ..Default::default() };
        let mut first = WheelOutput::default();
        let mut out = WheelOutput::default();
        for i in 0..60_000 {
            out = w.step(&input, 1e-3);
            if i == 1000 {
                first = out;
            }
        }
        assert!((out.slip_power / (out.forces.fy * vy).abs() - 1.0).abs() < 0.02, "{} W vs Fy vy", out.slip_power);
        assert!(w.thermal().surface > amb + 20.0, "surface {:.1} K", w.thermal().surface - amb);
        assert!(out.thermal_grip > first.thermal_grip + 0.02, "grip {} -> {}", first.thermal_grip, out.thermal_grip);
        let ratio = out.forces.fy / first.forces.fy;
        let expected = out.thermal_grip / first.thermal_grip;
        // Fy at 4 deg is near the peak, so it rises nearly with the factor.
        assert!(ratio > 1.0 && ratio < expected + 1e-3, "Fy x{ratio:.4}, grip x{expected:.4}");
        assert!(w.pressure() > 140e3 + 3e3, "pressure {:.1} kPa", w.pressure() / 1e3);
    }

    /// A locked wheel slides with the full sliding power through one spot
    /// of the tread (the same patch, here the lumped surface): it overheats
    /// within a second or two and loses grip.
    #[test]
    fn locked_wheel_overheats_the_surface() {
        let mut c = QuarterCar::new(thermal_wheel(), CORNER_MASS, 30.0);
        let start = c.wheel.thermal().surface;
        let grip0 = c.wheel.thermal_grip();
        let mut t = 0.0;
        while c.vx > 10.0 {
            c.step(0.0, 5000.0, 1e-3);
            t += 1e-3;
        }
        let rise = c.wheel.thermal().surface - start;
        let carcass = c.wheel.thermal().carcass - c.wheel.tire().thermal.warm().carcass;
        println!("locked 30 -> 10 m/s in {t:.2} s: surface +{rise:.1} K, carcass {carcass:+.1} K, grip {grip0:.3} -> {:.3}", c.wheel.thermal_grip());
        assert!(rise > 40.0, "surface +{rise:.1} K in {t:.2} s of sliding");
        assert!(c.wheel.thermal_grip() < grip0 - 0.01, "grip {grip0} -> {}", c.wheel.thermal_grip());
        // The carcass, 30 x the heat capacity, follows far behind.
        assert!(carcass < 0.2 * rise, "carcass {carcass:+.1} K");
    }

    #[test]
    fn standstill_slide_does_not_wind_up_the_carcass() {
        // The end of a low-speed spin: sliding sideways at 1 m/s with no
        // rolling, then stopped. The slip state must stay at the friction
        // limit, not metres of stored "deflection" to release later.
        let mut w = bare_wheel();
        let fz = CORNER_MASS * crate::GRAVITY;
        let input = |vy| WheelInput { fz, vy, ..Default::default() };
        for _ in 0..1000 {
            w.step(&input(1.0), 1e-3);
        }
        let out = w.step(&input(0.0), 1e-3);
        let full_sliding = (3.0 * w.tire().mf.peak_lateral(fz, 0.0) / w.tire().mf.cornering_stiffness(fz, 0.0)).atan();
        assert!(out.slip_angle.abs() <= full_sliding + 1e-9, "slip angle {} deg", out.slip_angle.to_degrees());
        assert!(out.slip_angle.abs().to_degrees() < 12.0);
    }

    #[test]
    fn sliding_at_speed_still_reaches_large_slip_angles() {
        // A real spin at speed: the narrow standstill cap must not apply.
        let mut w = bare_wheel();
        let fz = CORNER_MASS * crate::GRAVITY;
        w.set_rolling(20.0, fz);
        let vy = -20.0 * 60f64.to_radians().tan();
        let mut out = WheelOutput::default();
        for _ in 0..500 {
            out = w.step(&WheelInput { fz, vx: 20.0, vy, ..Default::default() }, 1e-3);
        }
        assert!((out.slip_angle.to_degrees() - 60.0).abs() < 1.0, "{} deg", out.slip_angle.to_degrees());
    }

    #[test]
    fn bore_torque_resists_steering_at_standstill() {
        let mut w = bare_wheel();
        let fz = CORNER_MASS * crate::GRAVITY;
        let max = w.tire().max_bore_torque(fz, 0.0);
        let turn = |w: &mut Wheel, rate| w.step(&WheelInput { fz, yaw_rate: rate, ..Default::default() }, 1e-3).bore_torque;
        let mut m = 0.0;
        for _ in 0..200 {
            m = turn(&mut w, 1.0); // turning left
        }
        assert!(m < 0.0 && (m + max).abs() < 1e-6, "saturates at -max: {m} vs {max}");
        for _ in 0..200 {
            m = turn(&mut w, -1.0);
        }
        assert!((m - max).abs() < 1e-6, "reverses: {m}");
        assert!((30.0..80.0).contains(&max), "bore limit {max} N m implausible");
    }

    #[test]
    fn bore_torque_fades_once_rolling() {
        // Steady cornering at 10 m/s: the wheel heading yaws with the car at
        // ~0.3 rad/s, but rolling keeps relaxing the twist.
        let mut w = bare_wheel();
        let fz = CORNER_MASS * crate::GRAVITY;
        w.set_rolling(10.0, fz);
        let mut m = 0.0;
        for _ in 0..1000 {
            m = w.step(&WheelInput { fz, vx: 10.0, yaw_rate: 0.3, ..Default::default() }, 1e-3).bore_torque;
        }
        assert!(m.abs() < 0.1 * w.tire().max_bore_torque(fz, 0.0), "bore torque {m} N m while rolling");
    }

    fn brush_wheel() -> Wheel {
        let mut w = bare_wheel();
        w.set_tire_model(TireModel::Brush).unwrap();
        w
    }

    fn brush_car(vx: f64) -> QuarterCar {
        QuarterCar::new(brush_wheel(), CORNER_MASS, vx)
    }

    #[test]
    fn brush_needs_a_brush_section() {
        // A tire file without its [brush] section (and its [brush.friction]).
        let data = TIRE;
        let (head, rest) = data.split_once("\n[brush]").expect("a [brush] section");
        let next = rest.match_indices("\n[").find(|(i, _)| !rest[i + 1..].starts_with("[brush.")).expect("a section after it").0;
        let without = format!("{head}{}", &rest[next..]);
        let tire = Arc::new(Tire::from_toml_str(&without).unwrap());
        assert!(tire.brush.is_none());
        let mut w = Wheel::new(tire, WheelParams::from_toml_str(WHEEL).unwrap());
        assert!(w.set_tire_model(TireModel::Brush).is_err());
        assert_eq!(w.tire_model(), TireModel::MagicFormula);
        assert_eq!("brush".parse::<TireModel>(), Ok(TireModel::Brush));
        assert_eq!("mf".parse::<TireModel>(), Ok(TireModel::MagicFormula));
        assert!("pacejka".parse::<TireModel>().is_err());
    }

    #[test]
    fn brush_free_rolling_and_standstill() {
        let mut c = brush_car(30.0);
        let mut last = WheelOutput::default();
        for _ in 0..3000 {
            last = c.step(0.0, 0.0, 1e-3);
        }
        assert!(last.slip_ratio.abs() < 2e-3, "slip ratio {}", last.slip_ratio);
        // Rolling resistance only: ~crr(v) g deceleration (APE-383's
        // speed-dependent crr, 0.019 at ~30 m/s).
        let lost = 30.0 - c.vx;
        let expected = crate::GRAVITY * c.wheel.tire().structure.rolling_resistance_at(29.7) * 3.0;
        assert!((lost / expected - 1.0).abs() < 0.15, "lost {lost} m/s in 3 s, expected ~{expected}");
        let mut c = brush_car(0.0);
        for _ in 0..5000 {
            assert!(c.step(0.0, 0.0, 1e-3).forces.fx.is_finite());
        }
        assert!(c.vx.abs() < 1e-9 && c.wheel.omega().abs() < 1e-9);
    }

    /// Locked, isothermal (the friction law at its reference temperature):
    /// the whole patch slides below the peak friction, the flash heating
    /// lowering it the more the faster it slides (APE-207: ~1.03 at 20 m/s
    /// against a peak of 1.45, the MF's 1.01; the mean from ~10 m/s to rest
    /// is ~1.29), then the bristles hold the car still.
    #[test]
    fn brush_locked_wheel_slides_at_mu_and_holds() {
        let mut c = brush_car(20.0);
        let dt = 1e-3;
        let tire = c.wheel.tire();
        let fz = tire.mf.nominal_load;
        let (peak, locked) = (tire.mf.peak_longitudinal(fz, 0.0) / fz, -tire.mf.pure_longitudinal(fz, -1.0, 0.0) / fz);
        let (mut t, mut v_half) = (0.0, None);
        while c.vx > 0.01 && t < 10.0 {
            c.step(0.0, 5000.0, dt);
            t += dt;
            if v_half.is_none() && t >= 0.5 {
                v_half = Some((t, c.vx));
            }
        }
        let (t0, v0) = v_half.unwrap();
        let decel = v0 / (t - t0) / crate::GRAVITY;
        assert!(decel > locked && decel < 0.95 * peak, "decel {decel} g vs the MF's locked {locked} and peak {peak}");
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

    /// A brush with a friction law takes the surface temperature itself:
    /// warm (at the law's reference temperature, pressures at the optimum)
    /// it gives the isothermal forces; cold it grips less through the law
    /// alone, more than the thermal window would take (that window is not
    /// applied on top).
    #[test]
    fn brush_friction_law_takes_the_temperature_itself() {
        let (fz, vx) = (1500.0, 25.0);
        let run = |w: &mut Wheel, alpha_deg: f64| {
            w.set_rolling(vx, fz);
            let vy = -vx * alpha_deg.to_radians().tan();
            (0..300).map(|_| w.step(&WheelInput { fz, vx, vy, ..Default::default() }, 1e-3)).last().unwrap()
        };
        let law = thermal_wheel().tire().brush.unwrap().friction.expect("the FF1600 front has a friction law");
        let mut iso = brush_wheel();
        let mut warm = thermal_wheel();
        warm.set_tire_model(TireModel::Brush).unwrap();
        let mut ref_state = warm.tire().thermal.warm();
        ref_state.surface = law.reference_temperature();
        warm.set_thermal(ref_state);
        let mut cold = thermal_wheel();
        cold.set_tire_model(TireModel::Brush).unwrap();
        cold.set_thermal(apex_tire::ThermalState::uniform(cold.ambient().air));
        let (a, b, c) = (run(&mut iso, 7.0), run(&mut warm, 7.0), run(&mut cold, 7.0));
        assert!((b.forces.fy / a.forces.fy - 1.0).abs() < 0.01, "warm {} vs isothermal {}", b.forces.fy, a.forces.fy);
        assert!((b.thermal_grip - 1.0).abs() < 0.01, "warm grip {}", b.thermal_grip);
        let window = cold.tire().thermal.grip(cold.thermal());
        assert!(c.forces.fy < 0.9 * window * b.forces.fy, "cold Fy {} vs warm {} (window {window})", c.forces.fy, b.forces.fy);
        assert!(c.thermal_grip < 0.9, "cold grip {}", c.thermal_grip);
    }

    /// The brush heats its tire with the slip power |Fy Vy| (APE-208): a
    /// cold tire cornering at 2.5 deg warms the same at 1 kHz and 360 Hz. It
    /// used to heat with the cells' force times slide, which at speed misses
    /// what slid through the patch and left within a step: a share of the
    /// slip power that fell with speed and step length (0.38 at 1 kHz, 0.14
    /// at 360 Hz at 20 m/s, 2 deg; `apex_tire::brush`, Heat).
    #[test]
    fn brush_heats_with_the_slip_power_at_any_step() {
        let (fz, vx, seconds) = (1500.0, 25.0, 20.0);
        let vy = -vx * 2.5f64.to_radians().tan();
        let warm = |rate: f64| {
            let mut w = thermal_wheel();
            w.set_tire_model(TireModel::Brush).unwrap();
            w.set_thermal(apex_tire::ThermalState::uniform(w.ambient().air));
            w.set_rolling(vx, fz);
            let steps = (seconds * rate).round() as usize;
            let out = (0..steps).map(|_| w.step(&WheelInput { fz, vx, vy, ..Default::default() }, 1.0 / rate)).last().unwrap();
            assert!((out.slip_power / (out.forces.fy * vy).abs() - 1.0).abs() < 0.02, "{} W vs Fy vy at {rate} Hz", out.slip_power);
            w.thermal().surface - w.ambient().air
        };
        let (fast, slow) = (warm(1000.0), warm(360.0));
        assert!(fast > 15.0, "surface +{fast:.1} K in {seconds} s");
        assert!((slow / fast - 1.0).abs() < 0.02, "surface +{fast:.1} K at 1 kHz, +{slow:.1} K at 360 Hz");
    }

    #[test]
    fn brush_stopping_is_step_size_independent() {
        let stop = |rate: f64| {
            let mut c = brush_car(20.0);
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
    fn brush_excess_drive_torque_spins_the_wheel() {
        let mut c = brush_car(0.0);
        let dt = 1e-3;
        // The most the friction law can give at this load: its curve peaks
        // at 1, times the load sensitivity's pressure factor.
        let (brush, fz) = (c.wheel.tire().brush.unwrap(), c.fz());
        let mean_pressure = |w: f64| fz / (2.0 * c.wheel.tire().brush_half_length(fz) * w);
        let mu = brush.friction_x * brush.friction.map_or(1.0, |l| l.pressure_factor(mean_pressure(l.contact_width)));
        let mut last = WheelOutput::default();
        for _ in 0..2000 {
            let v0 = c.vx;
            last = c.step(800.0, 0.0, dt);
            let accel_g = (c.vx - v0) / dt / crate::GRAVITY;
            assert!(accel_g <= mu * (1.0 + 1e-9), "accel {accel_g} g exceeds grip");
        }
        assert!(last.slip_ratio > 0.2, "slip ratio {} should be in wheelspin", last.slip_ratio);
        assert!(c.vx > 5.0, "car should still be accelerating, at {} m/s", c.vx);
    }

    /// Parked on a 20 % slope with the brake on: the bristles hold it by
    /// static friction (no creep). Brake off and drive: it pulls away
    /// without a stall or a jolt, rolling back no more than the carcass
    /// gives.
    #[test]
    fn brush_parks_on_a_slope_and_pulls_away() {
        let mut w = brush_wheel();
        let dt = 1e-3;
        let theta = 0.2f64.atan();
        let fz = CORNER_MASS * crate::GRAVITY * theta.cos();
        let downhill = CORNER_MASS * crate::GRAVITY * theta.sin(); // pulls backwards
        let (mut vx, mut x) = (0.0, 0.0);
        let step = |w: &mut Wheel, drive: f64, brake: f64, vx: &mut f64, x: &mut f64| {
            let out = w.step(&WheelInput { fz, vx: *vx, drive_torque: drive, brake_torque: brake, ..Default::default() }, dt);
            *vx += (out.forces.fx - downhill) / CORNER_MASS * dt;
            *x += *vx * dt;
            out
        };
        // The car rings on the carcass spring (damped) for a second or two.
        for _ in 0..2000 {
            step(&mut w, 0.0, 2000.0, &mut vx, &mut x);
        }
        let settled = x;
        for _ in 0..5000 {
            step(&mut w, 0.0, 2000.0, &mut vx, &mut x);
        }
        assert!((x - settled).abs() < 1e-6, "crept {} mm in 5 s", (x - settled) * 1e3);
        assert!(x < 0.0 && x > -0.02, "settled {} mm down the slope", x * 1e3);
        // Pull away with ~twice the holding torque.
        let torque = 2.0 * downhill * w.tire().loaded_radius(fz);
        let start = x;
        let mut lowest = x;
        let mut prev_vx = vx;
        let mut jerk: f64 = 0.0;
        for _ in 0..3000 {
            step(&mut w, torque, 0.0, &mut vx, &mut x);
            lowest = lowest.min(x);
            jerk = jerk.max(((vx - prev_vx) / dt).abs());
            prev_vx = vx;
        }
        assert!(start - lowest < 0.005, "rolled back {} mm", (start - lowest) * 1e3);
        assert!(vx > 2.0, "only {vx} m/s after 3 s");
        assert!(jerk < 2.0 * crate::GRAVITY, "peak acceleration {} g", jerk / crate::GRAVITY);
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
        // Rolling resistance only: ~crr(v) g deceleration (APE-383's
        // speed-dependent crr, 0.019 at ~30 m/s).
        let lost = 30.0 - c.vx;
        let expected = crate::GRAVITY * c.wheel.tire().structure.rolling_resistance_at(29.7) * 3.0;
        assert!((lost / expected - 1.0).abs() < 0.15, "lost {lost} m/s in 3 s, expected ~{expected}");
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

    #[test]
    fn deep_wheelspin_force_follows_the_true_slip() {
        // A rear wheel spun far past the cap at 4 m/s (first gear near the
        // limiter): the force must be the MF force at the true slip ratio,
        // not at the 1.5 cap.
        let tire = Arc::new(Tire::from_toml_str(include_str!("../../../data/tires/ff1600_rear_placeholder.toml")).unwrap());
        let params = WheelParams::from_toml_str(include_str!("../../../data/wheels/ff1600_rear_placeholder.toml")).unwrap();
        let mut w = Wheel::new(tire, params);
        w.set_thermal_grip(false); // isothermal MF reference
        let (fz, vx) = (1700.0, 4.0);
        w.set_rolling(vx, fz);
        let mut checked = 0;
        for _ in 0..3000 {
            let out = w.step(&WheelInput { fz, vx, drive_torque: 900.0, ..Default::default() }, 1e-3);
            let true_slip = (w.omega() * out.effective_radius - vx) / vx;
            // Once the carcass has caught up with the cap (relaxation lag).
            if out.slip_ratio > MAX_SLIP_RATIO {
                let expected = w.tire().mf.pure_longitudinal(fz, true_slip.min(MAX_FORCE_SLIP_RATIO), 0.0);
                assert!((out.forces.fx / expected - 1.0).abs() < 0.01, "kappa {true_slip:.2}: {} vs {expected}", out.forces.fx);
                checked += 1;
            }
        }
        assert!(checked > 100, "never reached deep wheelspin");
        let at_cap = w.tire().mf.pure_longitudinal(fz, MAX_SLIP_RATIO, 0.0);
        let sliding = w.tire().mf.pure_longitudinal(fz, MAX_FORCE_SLIP_RATIO, 0.0);
        assert!(at_cap > 1.1 * sliding, "cap {at_cap} vs sliding {sliding}");
    }
}
