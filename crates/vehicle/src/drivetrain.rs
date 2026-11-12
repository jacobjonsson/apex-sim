//! Engine, clutch, sequential gearbox and open differential.
//!
//! # Coupling
//!
//! The driveline is rigid: gearbox, final drive and differential carrier are
//! treated as massless between the clutch and the two driven wheels, and the
//! open differential splits torque equally. The only compliant element is the
//! clutch, a Coulomb friction coupling solved the same way as the brakes: the
//! torque that would make the slip exactly zero by the end of the step is
//! computed in closed form, and used if the clutch can transmit it (locked),
//! otherwise the clutch slips at capacity. No chatter at any step size.
//!
//! With engine speed `we`, carrier speed `wc = (wl + wr) / 2`, overall ratio
//! `G`, wheel inertia `Iw` and load torques `Ll`, `Lr` from the road, the
//! clutch torque `Tc` drives each wheel with `G Tc / 2`, and the slip after
//! one step is linear in `Tc`, which gives the lock-up torque:
//!
//! ```text
//!   s1 = s0 + dt [ (Te - Tc)/Ie - G (G Tc - Ll - Lr)/(2 Iw) ] = 0
//! ```
//!
//! # Driver aids standing in for missing controls
//!
//! - Automatic clutch when no clutch pedal is mapped: engaged by engine (or
//!   gearbox-side) speed, like a centrifugal launch clutch.
//! - Sequential shifts: ignition cut on upshifts, throttle blip on downshifts,
//!   and the clutch re-engages over a short ramp (stands in for dog-ring
//!   engagement compliance).
//!
//! Known simplifications: no driveline compliance (no shunt oscillation), no
//! transmission losses, no limited-slip diff, no reverse gear.

use serde::Deserialize;
use std::f64::consts::PI;

const RPM_TO_RAD_S: f64 = 2.0 * PI / 60.0;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EngineParams {
    /// Crank + flywheel + clutch-plate inertia [kg m^2].
    pub inertia: f64,
    pub idle_rpm: f64,
    pub rev_limit_rpm: f64,
    /// Full-throttle torque curve: [rpm, N m] pairs, ascending rpm.
    pub torque_curve: Vec<[f64; 2]>,
    /// Closed-throttle friction/pumping torque: a + b * rpm [N m].
    pub friction: [f64; 2],
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ClutchParams {
    /// Torque capacity when fully engaged [N m].
    pub max_torque: f64,
    /// Automatic clutch: starts biting / fully engaged at these rpm.
    pub auto_engage_rpm: [f64; 2],
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GearboxParams {
    /// Forward gear ratios, 1st first.
    pub ratios: Vec<f64>,
    pub final_drive: f64,
    /// Time in neutral during a shift [s].
    pub shift_time: f64,
    /// Clutch re-engagement ramp after a shift [s].
    pub engage_time: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DrivetrainParams {
    pub engine: EngineParams,
    pub clutch: ClutchParams,
    pub gearbox: GearboxParams,
}

impl DrivetrainParams {
    pub fn validate(&self) -> Result<(), String> {
        let e = &self.engine;
        let g = &self.gearbox;
        let curve_ok = e.torque_curve.len() >= 2 && e.torque_curve.windows(2).all(|w| w[1][0] > w[0][0]);
        let checks = [
            (e.inertia > 0.0, "engine.inertia must be > 0"),
            (e.idle_rpm > 0.0 && e.rev_limit_rpm > e.idle_rpm, "engine rpm range invalid"),
            (curve_ok, "engine.torque_curve needs >= 2 points with ascending rpm"),
            (self.clutch.max_torque > 0.0, "clutch.max_torque must be > 0"),
            (self.clutch.auto_engage_rpm[1] > self.clutch.auto_engage_rpm[0], "clutch.auto_engage_rpm must ascend"),
            (!g.ratios.is_empty() && g.ratios.iter().all(|&r| r > 0.0), "gearbox.ratios must be > 0"),
            (g.final_drive > 0.0, "gearbox.final_drive must be > 0"),
            (g.shift_time >= 0.0 && g.engage_time >= 0.0, "shift timings must be >= 0"),
        ];
        match checks.iter().find(|(ok, _)| !ok) {
            Some((_, msg)) => Err((*msg).to_owned()),
            None => Ok(()),
        }
    }

    /// Full-throttle torque at `rpm` [N m], linear between curve points,
    /// clamped at the ends.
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

    fn friction_torque(&self, rpm: f64) -> f64 {
        let [a, b] = self.engine.friction;
        a + b * rpm.max(0.0)
    }

    /// Overall ratio (engine turns per carrier turn) in `gear` (1-based).
    pub fn overall_ratio(&self, gear: usize) -> f64 {
        self.gearbox.ratios[gear - 1] * self.gearbox.final_drive
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct DrivetrainOutput {
    pub rpm: f64,
    /// 0 = neutral (also while shifting), 1.. = forward gears.
    pub gear: usize,
    pub engine_torque: f64,
    pub clutch_torque: f64,
    /// Engine speed minus gearbox input speed [rpm]; 0 when locked.
    pub clutch_slip_rpm: f64,
    /// Torque to each driven wheel [N m].
    pub wheel_torque: f64,
    /// True while the rev limiter is cutting.
    pub limiter: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Shift {
    target: usize,
    up: bool,
    remaining: f64,
}

#[derive(Debug, Clone)]
pub struct Drivetrain {
    params: DrivetrainParams,
    /// Engine speed [rad/s].
    omega: f64,
    /// Engaged gear, 0 = neutral.
    gear: usize,
    shift: Option<Shift>,
    /// Time since the last gear engaged [s], for the re-engagement ramp.
    since_engage: f64,
}

impl Drivetrain {
    /// Engine idling, first gear selected (the automatic clutch is open at
    /// idle, so the car does not creep).
    pub fn new(params: DrivetrainParams) -> Self {
        let omega = params.engine.idle_rpm * RPM_TO_RAD_S;
        Self { params, omega, gear: 1, shift: None, since_engage: f64::INFINITY }
    }

    pub fn params(&self) -> &DrivetrainParams {
        &self.params
    }

    pub fn gear(&self) -> usize {
        self.gear
    }

    pub fn rpm(&self) -> f64 {
        self.omega / RPM_TO_RAD_S
    }

    /// Place the engine in the gear that suits `carrier_omega` (as if the car
    /// had been driving): highest gear above ~3500 rpm, else first.
    pub fn match_speed(&mut self, carrier_omega: f64) {
        let n = self.params.gearbox.ratios.len();
        let gear = (1..=n)
            .rev()
            .find(|&g| carrier_omega * self.params.overall_ratio(g) / RPM_TO_RAD_S >= 3500.0)
            .unwrap_or(1);
        self.gear = gear;
        self.shift = None;
        self.since_engage = f64::INFINITY;
        let idle = self.params.engine.idle_rpm * RPM_TO_RAD_S;
        self.omega = (carrier_omega * self.params.overall_ratio(gear)).max(idle);
    }

    pub fn shift_up(&mut self) {
        self.request_shift(true);
    }

    pub fn shift_down(&mut self) {
        self.request_shift(false);
    }

    fn request_shift(&mut self, up: bool) {
        // One shift at a time, and not until the last one has fully bitten:
        // stops a held paddle (or a still-high rpm) from chaining shifts.
        if self.shift.is_some() || self.since_engage < self.params.gearbox.engage_time {
            return;
        }
        let n = self.params.gearbox.ratios.len();
        let target = if up { (self.gear + 1).min(n) } else { self.gear.saturating_sub(1).max(1) };
        if target != self.gear {
            self.shift = Some(Shift { target, up, remaining: self.params.gearbox.shift_time });
            self.gear = 0;
        }
    }

    /// Advance one step. `wheel_omegas` and `load_torques` are the two driven
    /// wheels' spin rates and road load torques (from
    /// [`crate::Wheel::load_torque`]); `wheel_inertia` is one wheel's. Returns
    /// the drive torque to apply to each wheel this step.
    pub fn step(
        &mut self,
        throttle: f64,
        clutch_pedal: Option<f64>,
        wheel_omegas: [f64; 2],
        load_torques: [f64; 2],
        wheel_inertia: f64,
        dt: f64,
    ) -> DrivetrainOutput {
        let p = &self.params;

        // Shift sequencing.
        let mut cutting = false;
        let mut blipping = false;
        if let Some(mut s) = self.shift {
            s.remaining -= dt;
            if s.remaining <= 0.0 {
                self.gear = s.target;
                self.shift = None;
                self.since_engage = 0.0;
            } else {
                cutting = s.up;
                blipping = !s.up;
                self.shift = Some(s);
            }
        }
        self.since_engage += dt;

        // Engine torque: throttle blends between friction and full torque.
        let rpm = self.rpm();
        let limiter = rpm >= p.engine.rev_limit_rpm;
        // Idle governor: proportional, ~25 rpm droop, ~30 ms time constant.
        let idle_assist = ((p.engine.idle_rpm - rpm) / 100.0).clamp(0.0, 1.0) * 0.5;
        let mut th = throttle.clamp(0.0, 1.0).max(idle_assist);
        if blipping {
            th = th.max(0.5);
        }
        if cutting || limiter {
            th = 0.0;
        }
        let friction = p.friction_torque(rpm);
        let engine_torque = th * (p.full_throttle_torque(rpm) + friction) - friction;

        let carrier = 0.5 * (wheel_omegas[0] + wheel_omegas[1]);
        let ie = p.engine.inertia;
        let mut out = DrivetrainOutput { gear: self.gear, engine_torque, limiter, ..Default::default() };

        if self.gear == 0 {
            self.omega += engine_torque / ie * dt;
        } else {
            let g = p.overall_ratio(self.gear);
            let input_omega = carrier * g;
            let engagement = match clutch_pedal {
                Some(pedal) => 1.0 - pedal.clamp(0.0, 1.0),
                None => {
                    let [lo, hi] = p.clutch.auto_engage_rpm;
                    let driving = (self.omega.max(input_omega) / RPM_TO_RAD_S - lo) / (hi - lo);
                    smoothstep(driving.clamp(0.0, 1.0))
                }
            };
            let ramp = if p.gearbox.engage_time > 0.0 { (self.since_engage / p.gearbox.engage_time).min(1.0) } else { 1.0 };
            let capacity = p.clutch.max_torque * engagement * ramp;

            // Torque that brings the slip to exactly zero this step.
            let slip = self.omega - input_omega;
            let lsum = load_torques[0] + load_torques[1];
            let lock = (slip / dt + engine_torque / ie + g * lsum / (2.0 * wheel_inertia))
                / (1.0 / ie + g * g / (2.0 * wheel_inertia));
            let clutch = lock.clamp(-capacity, capacity);

            self.omega += (engine_torque - clutch) / ie * dt;
            out.clutch_torque = clutch;
            out.wheel_torque = 0.5 * g * clutch;
            out.clutch_slip_rpm = (self.omega - input_omega) / RPM_TO_RAD_S;
        }

        // A stalled engine is restarted at idle: no starter-motor model yet.
        let idle = p.engine.idle_rpm * RPM_TO_RAD_S;
        if self.omega < 0.3 * idle {
            self.omega = idle;
        }
        out.rpm = self.rpm();
        out
    }
}

fn smoothstep(x: f64) -> f64 {
    x * x * (3.0 - 2.0 * x)
}
