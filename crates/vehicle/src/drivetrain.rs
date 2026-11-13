//! Engine, clutch, gearbox (sequential or H-pattern, with reverse), compliant
//! driveline with losses, and an open or limited-slip differential.
//!
//! # Layout and state
//!
//! ```text
//!   engine (Ie) -- clutch -- gearbox, ratio G, efficiency eta -- gear node (Ig)
//!       -- driveline spring k, damper c -- differential -- two wheels (Iw each)
//! ```
//!
//! Speeds are referred to the differential carrier: the gear node turns at
//! `wg`, the carrier at the mean wheel speed `wm = (wl + wr) / 2`, and the
//! driveline twist `theta` (half-shafts, CV joints and gearbox shafts lumped
//! into one torsional spring at the carrier) carries the shaft torque
//! `Ts = k theta + c (wg - wm)` into the differential. The gear node is the
//! gearbox output, crown wheel, differential and the shafts' own inertia.
//!
//! # Solving a step
//!
//! The clutch is a Coulomb friction coupling and the spring is integrated
//! implicitly (backward Euler on the twist), so the whole driveline is solved
//! in closed form each step, stable at any step size and without chatter:
//!
//! 1. With the clutch torque `Tc` as the only unknown, the end-of-step shaft
//!    torque is linear in it: `Ts = A + B Gf Tc`, where `Gf` is the torque
//!    ratio (`G eta` when the engine drives, `G / eta` on the overrun).
//! 2. The torque that makes the clutch slip `we - G wg` exactly zero by the
//!    end of the step is then linear too. If the clutch can carry it, it is
//!    locked; otherwise it slips at its capacity.
//! 3. The differential splits `Ts` equally; a limited-slip differential adds
//!    a transfer torque between the wheels, solved the same way (the torque
//!    that equalises the wheel speeds, clamped to its locking capacity
//!    `preload + ramp |Ts|`).
//!
//! Road loads and brakes are the wheels' own business: the solve uses the
//! road load torques from this step's contact, and the brake clamp acts when
//! the wheels integrate. The twist is updated afterwards from the wheels'
//! actual new speeds ([`Drivetrain::integrate_twist`]).
//!
//! The lowest driveline mode is the "shunt": the engine (reflected through
//! the gearbox, `Ie G^2`) bouncing on the driveline spring against the
//! road-held wheels, ~5.6 Hz in first gear and ~14 Hz in fourth with the
//! placeholder car. Tip-in and tip-out excite it.
//!
//! # Transmission losses
//!
//! A load-dependent mesh efficiency `eta` (power flowing either way loses the
//! same fraction) and a speed-dependent drag at the gear node (oil churning,
//! bearings, seals), `a + b |wg|`, present in neutral too.
//!
//! # Gear selection
//!
//! Gears are `i32`: -1 reverse, 0 neutral, 1.. forward. Two ways to select:
//!
//! - **Sequential** ([`Drivetrain::shift_up`], [`Drivetrain::shift_down`]):
//!   R, N, 1, 2, ... with driver aids: ignition cut on upshifts, throttle
//!   blip on downshifts, and a short clutch re-engagement ramp. Down from
//!   first (to neutral) and from neutral (to reverse) only when nearly
//!   stopped. Used by the robot driver and paddles.
//! - **H-pattern** ([`Drivetrain::set_lever`]): the lever position each step.
//!   Leaving a slot always pulls the gear out. A dog-engagement gearbox
//!   (FF1600 Hewland, no synchromesh) then only goes into the new gear if the
//!   clutch is disengaged or the speeds across the dogs already match; until
//!   then it grinds in neutral (`DrivetrainOutput::grinding`). Reverse (a
//!   sliding idler) only goes in nearly stopped. No aids.
//!
//! The clutch is the pedal when one is mapped (with a bite range over the
//! pedal travel), otherwise an automatic clutch engaged by engine speed,
//! like a centrifugal launch clutch.
//!
//! Known simplifications: one lumped driveline spring before the differential
//! (the half-shafts' differential-mode twist is not modelled); the gearbox
//! input shaft has no inertia of its own (in neutral or declutched it is
//! assumed to follow). Stall: an engine dragged below ~30 % of idle by the
//! clutch dies and stays dead while the clutch still transmits; it restarts
//! at idle (an idealised starter) once the clutch is free or the box is in
//! neutral, or bump-starts if the wheels drag it back above half idle.

use serde::Deserialize;
use std::f64::consts::PI;

const RPM_TO_RAD_S: f64 = 2.0 * PI / 60.0;

/// Neutral and reverse in the `i32` gear numbering.
pub const NEUTRAL: i32 = 0;
pub const REVERSE: i32 = -1;

/// Below this gear-node speed [rad/s at the carrier, ~1.4 m/s at the road]
/// a sequential box may go from first to neutral and from neutral to reverse.
const SEQUENTIAL_LOCKOUT_SPEED: f64 = 5.0;

/// A dog box engages without the clutch only when the speeds across the dogs
/// are this close [rpm at the engine].
const DOG_MATCH_RPM: f64 = 300.0;

/// Clutch engagement below which the gearbox input is free enough for the
/// dogs to go in whatever the speed difference.
const DOG_FREE_ENGAGEMENT: f64 = 0.05;

/// Gear-node speed over which drag fades in around zero [rad/s].
const DRAG_SMOOTHING: f64 = 1.0;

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
    /// Clutch pedal travel (0 = released, 1 = floored) where the clutch is
    /// fully engaged / fully free; capacity is linear in between.
    #[serde(default = "default_pedal_travel")]
    pub pedal_travel: [f64; 2],
}

fn default_pedal_travel() -> [f64; 2] {
    [0.3, 0.7]
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GearboxParams {
    /// Forward gear ratios, 1st first.
    pub ratios: Vec<f64>,
    /// Reverse gear ratio (positive; the direction comes from the idler).
    pub reverse_ratio: f64,
    pub final_drive: f64,
    /// Time in neutral during a sequential shift [s].
    pub shift_time: f64,
    /// Clutch re-engagement ramp after a sequential shift [s].
    pub engage_time: f64,
}

/// Gearbox output to the wheels, referred to the differential carrier.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DrivelineParams {
    /// Gearbox output, crown wheel, differential and shafts [kg m^2].
    pub inertia: f64,
    /// Lumped torsional stiffness of shafts and joints [N m/rad].
    pub stiffness: f64,
    /// Torsional damping [N m s/rad].
    pub damping: f64,
    /// Gearbox + final drive mesh efficiency [-], either power direction.
    pub efficiency: f64,
    /// Spin losses at the carrier: a + b * |omega| [N m, N m s/rad].
    pub drag: [f64; 2],
}

/// Clutch-pack (Salisbury) limited-slip differential: locking capacity
/// `preload + ramp * |shaft torque|`, with separate ramps on power and coast.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LsdParams {
    pub preload: f64,
    pub power_ramp: f64,
    pub coast_ramp: f64,
}

#[derive(Debug, Clone, Deserialize)]
pub struct DrivetrainParams {
    pub engine: EngineParams,
    pub clutch: ClutchParams,
    pub gearbox: GearboxParams,
    pub driveline: DrivelineParams,
    /// None = open differential.
    pub lsd: Option<LsdParams>,
}

impl DrivetrainParams {
    pub fn validate(&self) -> Result<(), String> {
        let e = &self.engine;
        let g = &self.gearbox;
        let d = &self.driveline;
        let c = &self.clutch;
        let curve_ok = e.torque_curve.len() >= 2 && e.torque_curve.windows(2).all(|w| w[1][0] > w[0][0]);
        let lsd_ok = self.lsd.as_ref().is_none_or(|l| l.preload >= 0.0 && l.power_ramp >= 0.0 && l.coast_ramp >= 0.0);
        let checks = [
            (e.inertia > 0.0, "engine.inertia must be > 0"),
            (e.idle_rpm > 0.0 && e.rev_limit_rpm > e.idle_rpm, "engine rpm range invalid"),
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
            (d.inertia > 0.0 && d.stiffness > 0.0 && d.damping >= 0.0, "driveline inertia/stiffness/damping invalid"),
            (d.efficiency > 0.0 && d.efficiency <= 1.0, "driveline.efficiency must be in (0, 1]"),
            (d.drag[0] >= 0.0 && d.drag[1] >= 0.0, "driveline.drag must be >= 0"),
            (lsd_ok, "lsd preload and ramps must be >= 0"),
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

    /// Number of forward gears.
    pub fn forward_gears(&self) -> i32 {
        self.gearbox.ratios.len() as i32
    }

    /// Overall ratio (engine turns per carrier turn) in `gear`: negative in
    /// reverse, 0 in neutral or a gear the box does not have.
    pub fn overall_ratio(&self, gear: i32) -> f64 {
        let g = &self.gearbox;
        match gear {
            REVERSE => -g.reverse_ratio * g.final_drive,
            1.. => g.ratios.get(gear as usize - 1).map_or(0.0, |r| r * g.final_drive),
            _ => 0.0,
        }
    }

    /// Clutch engagement 0..=1 for a pedal position (1 = floored).
    pub fn pedal_engagement(&self, pedal: f64) -> f64 {
        let [engaged, free] = self.clutch.pedal_travel;
        ((free - pedal) / (free - engaged)).clamp(0.0, 1.0)
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct DrivetrainOutput {
    pub rpm: f64,
    /// -1 = reverse, 0 = neutral (also while shifting), 1.. = forward gears.
    pub gear: i32,
    pub engine_torque: f64,
    pub clutch_torque: f64,
    /// Engine speed minus gearbox input speed [rpm]; 0 when locked.
    pub clutch_slip_rpm: f64,
    /// Driveline (shaft) torque into the differential [N m at the carrier].
    pub shaft_torque: f64,
    /// Drive torque to the left and right driven wheels [N m].
    pub wheel_torques: [f64; 2],
    /// Torque the limited-slip differential moves from right to left [N m].
    pub lsd_torque: f64,
    /// Power lost in the gearbox (mesh and drag) [W].
    pub loss_power: f64,
    /// True while the rev limiter is cutting.
    pub limiter: bool,
    /// H-pattern: the lever is in a gear slot that will not go in (clutch
    /// engaged and speeds not matched).
    pub grinding: bool,
    /// The engine has stalled (clutch pedal released at too low a speed);
    /// it restarts once the clutch is pressed or the box is in neutral.
    pub stalled: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Shift {
    target: i32,
    up: bool,
    remaining: f64,
}

#[derive(Debug, Clone)]
pub struct Drivetrain {
    params: DrivetrainParams,
    /// Engine speed [rad/s].
    omega: f64,
    /// Gear node (gearbox output) speed, referred to the carrier [rad/s].
    gear_node_omega: f64,
    /// Driveline twist at the carrier [rad].
    twist: f64,
    /// Engaged gear: -1 reverse, 0 neutral.
    gear: i32,
    shift: Option<Shift>,
    /// Time since the last gear engaged [s], for the re-engagement ramp.
    since_engage: f64,
    /// H-pattern lever position, or None in sequential mode.
    lever: Option<i32>,
    /// Clutch torque last step, to pick the power direction for losses.
    last_clutch_torque: f64,
    /// Engine stalled (no fuel, no idle governor) until restarted.
    stalled: bool,
}

impl Drivetrain {
    /// Engine idling, first gear selected (the automatic clutch is open at
    /// idle, so the car does not creep).
    pub fn new(params: DrivetrainParams) -> Self {
        let omega = params.engine.idle_rpm * RPM_TO_RAD_S;
        Self {
            params,
            omega,
            gear_node_omega: 0.0,
            twist: 0.0,
            gear: 1,
            shift: None,
            since_engage: f64::INFINITY,
            lever: None,
            last_clutch_torque: 0.0,
            stalled: false,
        }
    }

    pub fn params(&self) -> &DrivetrainParams {
        &self.params
    }

    pub fn gear(&self) -> i32 {
        self.gear
    }

    pub fn rpm(&self) -> f64 {
        self.omega / RPM_TO_RAD_S
    }

    /// Driveline twist at the carrier [rad].
    pub fn twist(&self) -> f64 {
        self.twist
    }

    /// Place the engine in the gear that suits `carrier_omega` (as if the car
    /// had been driving): highest gear above ~3500 rpm, else first. Relaxes
    /// the driveline. Keeps the H-pattern lever mode, with the lever moved to
    /// that gear.
    pub fn match_speed(&mut self, carrier_omega: f64) {
        let n = self.params.forward_gears();
        let gear = (1..=n)
            .rev()
            .find(|&g| carrier_omega * self.params.overall_ratio(g) / RPM_TO_RAD_S >= 3500.0)
            .unwrap_or(1);
        self.gear = gear;
        self.shift = None;
        self.since_engage = f64::INFINITY;
        self.gear_node_omega = carrier_omega;
        self.twist = 0.0;
        self.last_clutch_torque = 0.0;
        self.stalled = false;
        if self.lever.is_some() {
            self.lever = Some(gear);
        }
        let idle = self.params.engine.idle_rpm * RPM_TO_RAD_S;
        self.omega = (carrier_omega * self.params.overall_ratio(gear)).max(idle);
    }

    /// Sequential shift requests (ignored in H-pattern mode and while a
    /// shift is in progress).
    pub fn shift_up(&mut self) {
        self.request_shift(true);
    }

    pub fn shift_down(&mut self) {
        self.request_shift(false);
    }

    fn request_shift(&mut self, up: bool) {
        // One shift at a time, and not until the last one has fully bitten:
        // stops a held paddle (or a still-high rpm) from chaining shifts.
        if self.lever.is_some() || self.shift.is_some() || self.since_engage < self.params.gearbox.engage_time {
            return;
        }
        let n = self.params.forward_gears();
        let slow = self.gear_node_omega.abs() < SEQUENTIAL_LOCKOUT_SPEED;
        let target = match (up, self.gear) {
            (true, g) => (g + 1).min(n),
            (false, g) if g > 1 => g - 1,
            // First to neutral, neutral to reverse: only nearly stopped.
            (false, g) if slow => (g - 1).max(REVERSE),
            (false, g) => g,
        };
        if target != self.gear {
            self.shift = Some(Shift { target, up, remaining: self.params.gearbox.shift_time });
            self.gear = NEUTRAL;
        }
    }

    /// H-pattern lever position (-1 reverse, 0 neutral, 1.. gears), set every
    /// step while a shifter is in use; None returns to sequential mode with
    /// whatever gear is engaged.
    pub fn set_lever(&mut self, lever: Option<i32>) {
        self.lever = lever.map(|g| g.clamp(REVERSE, self.params.forward_gears()));
        if self.lever.is_some() {
            self.shift = None;
        }
    }

    /// Whether the dogs of `target` can go in now (H-pattern).
    fn can_engage(&self, target: i32, clutch_pedal: Option<f64>) -> bool {
        // Reverse is a sliding idler with no dogs to match: like the
        // sequential box, it only goes in nearly stopped.
        if target == REVERSE && self.gear_node_omega.abs() >= SEQUENTIAL_LOCKOUT_SPEED {
            return false;
        }
        let Some(pedal) = clutch_pedal else {
            return true; // no clutch pedal: aided, the auto clutch handles it
        };
        if self.params.pedal_engagement(pedal) <= DOG_FREE_ENGAGEMENT {
            return true;
        }
        let across = self.omega - self.params.overall_ratio(target) * self.gear_node_omega;
        across.abs() < DOG_MATCH_RPM * RPM_TO_RAD_S
    }

    /// Advance one step. `wheel_omegas` and `load_torques` are the two driven
    /// wheels' (left, right) spin rates and road load torques (from
    /// [`crate::Wheel::load_torque`]); `wheel_inertia` is one wheel's. Returns
    /// the drive torque to apply to each wheel this step. Call
    /// [`Self::integrate_twist`] once the wheels have integrated.
    pub fn step(
        &mut self,
        throttle: f64,
        clutch_pedal: Option<f64>,
        wheel_omegas: [f64; 2],
        load_torques: [f64; 2],
        wheel_inertia: f64,
        dt: f64,
    ) -> DrivetrainOutput {
        let mut grinding = false;

        // Gear selection.
        let mut cutting = false;
        let mut blipping = false;
        if let Some(target) = self.lever {
            if target != self.gear {
                self.gear = NEUTRAL; // the lever has left the slot
                if target != NEUTRAL {
                    if self.can_engage(target, clutch_pedal) {
                        self.gear = target;
                        // With a pedal the driver owns the clutch; without
                        // one, ramp it in like a sequential shift.
                        self.since_engage = if clutch_pedal.is_some() { f64::INFINITY } else { 0.0 };
                    } else {
                        grinding = true;
                    }
                }
            }
        } else if let Some(mut s) = self.shift {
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

        let p = &self.params;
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
        let engine_torque = if self.stalled {
            // Dead engine: friction only, smoothed through zero speed.
            -friction * (self.omega / DRAG_SMOOTHING).tanh()
        } else {
            th * (p.full_throttle_torque(rpm) + friction) - friction
        };

        // Driveline, implicit in the spring: with the gearbox torque at the
        // gear node Tg, the end-of-step shaft torque is Ts = a + b Tg.
        let d = &p.driveline;
        let ie = p.engine.inertia;
        let ig = d.inertia;
        let iw2 = 2.0 * wheel_inertia;
        let wg = self.gear_node_omega;
        let wm = 0.5 * (wheel_omegas[0] + wheel_omegas[1]);
        let lsum = load_torques[0] + load_torques[1];
        let drag = (d.drag[0] + d.drag[1] * wg.abs()) * (wg / DRAG_SMOOTHING).tanh();
        let kk = d.stiffness * dt + d.damping;
        let den = 1.0 + kk * dt * (1.0 / ig + 1.0 / iw2);
        let a = (d.stiffness * self.twist + kk * (wg - wm) + kk * dt * (lsum / iw2 - drag / ig)) / den;
        let b = kk * dt / (ig * den);

        let mut out = DrivetrainOutput { gear: self.gear, engine_torque, limiter, grinding, ..Default::default() };
        let mut capacity = 0.0;
        let (clutch, tg) = if self.gear == NEUTRAL {
            (0.0, 0.0)
        } else {
            let g = p.overall_ratio(self.gear);
            let input_omega = wg * g;
            let engagement = match clutch_pedal {
                Some(pedal) => p.pedal_engagement(pedal),
                None => {
                    let [lo, hi] = p.clutch.auto_engage_rpm;
                    let driving = (self.omega.max(input_omega) / RPM_TO_RAD_S - lo) / (hi - lo);
                    smoothstep(driving.clamp(0.0, 1.0))
                }
            };
            let ramp = if p.gearbox.engage_time > 0.0 { (self.since_engage / p.gearbox.engage_time).min(1.0) } else { 1.0 };
            capacity = p.clutch.max_torque * engagement * ramp;

            // Torque that brings the clutch slip to exactly zero this step,
            // for a torque ratio gf:
            //   s0/dt + Te/Ie + G (a + drag)/Ig = Tc [1/Ie + G gf (1 - b)/Ig]
            let slip = self.omega - input_omega;
            let lock = |gf: f64| {
                (slip / dt + engine_torque / ie + g * (a + drag) / ig) / (1.0 / ie + g * gf * (1.0 - b) / ig)
            };
            // Efficiency depends on which way power flows (sign of Tc):
            // try last step's direction, then the other; if neither is
            // consistent the clutch torque is ~0 and so is the loss.
            let eta = d.efficiency;
            // (The engine drives when Tc has the sign of its speed; it only
            // turns backwards when stalled.)
            let forward = self.omega >= 0.0;
            let gf_for = |tc: f64| if (tc >= 0.0) == forward { g * eta } else { g / eta };
            let first = gf_for(self.last_clutch_torque);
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
            let tc = tc.clamp(-capacity, capacity);
            (tc, gf * tc)
        };
        let shaft = a + b * tg;
        self.gear_node_omega = wg + (tg - shaft - drag) / ig * dt;
        self.omega += (engine_torque - clutch) / ie * dt;
        self.last_clutch_torque = clutch;
        if self.gear != NEUTRAL {
            let g = p.overall_ratio(self.gear);
            out.clutch_slip_rpm = (self.omega - g * self.gear_node_omega) / RPM_TO_RAD_S;
            out.loss_power = (clutch * g - tg) * self.gear_node_omega;
        }
        out.loss_power += drag * self.gear_node_omega;

        // Differential: equal split, plus a limited-slip transfer that would
        // equalise the wheel speeds this step, up to its capacity.
        let lsd = p.lsd.as_ref().map_or(0.0, |l| {
            let ramp = if shaft >= 0.0 { l.power_ramp } else { l.coast_ramp };
            let capacity = l.preload + ramp * shaft.abs();
            let equalise = 0.5 * ((load_torques[0] - load_torques[1]) - (wheel_omegas[0] - wheel_omegas[1]) * wheel_inertia / dt);
            equalise.clamp(-capacity, capacity)
        });

        out.clutch_torque = clutch;
        out.shaft_torque = shaft;
        out.lsd_torque = lsd;
        out.wheel_torques = [0.5 * shaft + lsd, 0.5 * shaft - lsd];

        // Stall when the clutch drags the engine down; restart at idle (an
        // idealised starter) once nothing holds it, or bump-start.
        let idle = p.engine.idle_rpm * RPM_TO_RAD_S;
        if !self.stalled && self.omega < 0.3 * idle {
            self.stalled = true;
        }
        if self.stalled {
            if capacity <= DOG_FREE_ENGAGEMENT * p.clutch.max_torque {
                self.stalled = false;
                self.omega = idle;
            } else if self.omega > 0.5 * idle {
                self.stalled = false;
            }
        }
        out.stalled = self.stalled;
        out.rpm = self.rpm();
        out
    }

    /// Advance the driveline twist with the driven wheels' speeds after they
    /// have integrated this step (implicit: the gear node is already at its
    /// end-of-step speed).
    pub fn integrate_twist(&mut self, wheel_omegas: [f64; 2], dt: f64) {
        let wm = 0.5 * (wheel_omegas[0] + wheel_omegas[1]);
        self.twist += (self.gear_node_omega - wm) * dt;
    }
}

fn smoothstep(x: f64) -> f64 {
    x * x * (3.0 - 2.0 * x)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::CarParams;

    const CAR: &str = include_str!("../../../data/cars/ff1600_placeholder.toml");

    fn params() -> DrivetrainParams {
        let car: CarParams = toml::from_str(CAR).unwrap();
        car.drivetrain()
    }

    /// Two driven wheels as plain inertias with given road load torques; the
    /// load can be a linear "road" spring-damper to the wheel speed.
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
            let out = self.dt.step(throttle, clutch, self.omegas, loads, self.inertia, h);
            for ((omega, torque), load) in self.omegas.iter_mut().zip(out.wheel_torques).zip(loads) {
                *omega += (torque - load) / self.inertia * h;
            }
            self.dt.integrate_twist(self.omegas, h);
            out
        }
    }

    /// Frequency [Hz] of a signal from its mean-crossings (after `skip`).
    fn frequency(samples: &[f64], h: f64) -> f64 {
        let mean = samples.iter().sum::<f64>() / samples.len() as f64;
        let crossings: Vec<usize> = samples
            .windows(2)
            .enumerate()
            .filter(|(_, w)| (w[0] - mean) <= 0.0 && (w[1] - mean) > 0.0)
            .map(|(i, _)| i)
            .collect();
        let n = crossings.len() - 1;
        n as f64 / ((crossings[n] - crossings[0]) as f64 * h)
    }

    /// Shunt: the engine on the driveline spring against wheels held by the
    /// road (huge inertia). A throttle step from a steady locked cruise rings
    /// at sqrt(k / (Ie G^2 + Ig)) / 2 pi, damped.
    fn shunt(gear: i32, h: f64) -> (f64, f64, Vec<f64>) {
        let p = params();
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
        let inertia = p.engine.inertia * g * g + d.inertia;
        let wn = (d.stiffness / inertia).sqrt();
        let zeta = d.damping / (2.0 * (d.stiffness * inertia).sqrt());
        let expected = wn * (1.0 - zeta * zeta).sqrt() / (2.0 * PI);
        (frequency(&shaft[..(0.8 / h) as usize], h), expected, shaft)
    }

    #[test]
    fn shunt_frequency_matches_the_two_mass_model() {
        for gear in [1, 4] {
            let (f, expected, shaft) = shunt(gear, 1e-3);
            assert!((f / expected - 1.0).abs() < 0.03, "gear {gear}: {f:.2} Hz vs {expected:.2} Hz");
            // Overshoot: the tip-in rings above the new steady torque.
            let last = *shaft.last().unwrap();
            let peak = shaft.iter().copied().fold(f64::MIN, f64::max);
            assert!(peak > 1.2 * last, "gear {gear}: peak {peak:.0} vs settled {last:.0} N m");
        }
        // Placeholder car: ~5.6 Hz in first, ~14 Hz in fourth.
        let (f1, ..) = shunt(1, 1e-3);
        assert!((4.0..8.0).contains(&f1), "first gear shunt {f1:.2} Hz");
    }

    #[test]
    fn shunt_is_step_size_independent() {
        let (fast, ..) = shunt(1, 1e-3);
        let (slow, ..) = shunt(1, 1.0 / 360.0);
        assert!((fast / slow - 1.0).abs() < 0.03, "{fast:.2} vs {slow:.2} Hz");
    }

    #[test]
    fn steady_drive_loses_the_mesh_efficiency_and_drag() {
        let p = params();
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
        // Engine braking: the wheels drive the engine, which absorbs only
        // eta of what the wheels give up.
        let p = params();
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
        assert!(out.wheel_torques[0] < 0.0);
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

        // Rolling: first stays first.
        let mut rolling = Rig::new(p, 1e9);
        rolling.dt.match_speed(20.0);
        rolling.omegas = [20.0; 2];
        rolling.dt.shift_down();
        for _ in 0..200 {
            rolling.step(0.0, None, [0.0; 2], 1e-3);
        }
        assert_eq!(rolling.dt.gear(), 1);
    }

    /// In third at 4500 rpm on a road-held rig, H-pattern.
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
        // Straight from third to second, clutch engaged, no blip: second
        // wants ~6100 rpm, the engine is at 4500. It must not go in.
        let mut rig = in_third();
        rig.dt.set_lever(Some(2));
        let out = rig.step(0.0, Some(0.0), [0.0; 2], 1e-3);
        assert!(out.grinding && out.gear == NEUTRAL, "{out:?}");

        // Clutch floored: it goes in, and the clutch then has to take up
        // the speed difference as the pedal comes back.
        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        assert!(!out.grinding && out.gear == 2, "{out:?}");
        let mut slip_seen: f64 = 0.0;
        for i in 0..1000 {
            let pedal = (1.0 - f64::from(i) / 300.0).max(0.0);
            let out = rig.step(0.3, Some(pedal), [0.0; 2], 1e-3);
            slip_seen = slip_seen.max(out.clutch_slip_rpm.abs());
        }
        let out = rig.step(0.3, Some(0.0), [0.0; 2], 1e-3);
        assert!(slip_seen > 1000.0, "slip seen {slip_seen}");
        assert!(out.clutch_slip_rpm.abs() < 1.0, "locked again: {}", out.clutch_slip_rpm);
        let expected = rig.omegas[0] * rig.dt.params().overall_ratio(2) / RPM_TO_RAD_S;
        assert!((out.rpm - expected).abs() < 50.0, "{} rpm vs {expected}", out.rpm);
    }

    #[test]
    fn h_pattern_clutchless_shift_with_matched_revs_goes_in() {
        let mut rig = in_third();
        // Lever to neutral, blip the engine up to second's speed, then in.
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
        // Rolling forward in third, clutch floored: reverse grinds.
        let mut rig = in_third();
        rig.dt.set_lever(Some(REVERSE));
        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        assert!(out.grinding && out.gear == NEUTRAL, "{out:?}");
        // Stopped: it goes in.
        let mut rig = Rig::new(params(), 5.0);
        rig.dt.set_lever(Some(REVERSE));
        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        assert!(!out.grinding && out.gear == REVERSE, "{out:?}");
    }

    #[test]
    fn stalls_against_held_wheels_and_restarts_with_the_clutch_pressed() {
        // First gear, wheels held by the road, pedal let straight out at
        // idle: the engine dies and stays dead until the clutch is pressed.
        // The driveline wound up by the stall rings down (only its own
        // damper here) instead of being kicked by restarts.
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
                assert!(out.stalled, "restarted on its own at step {i}");
                shaft.push(out.shaft_torque.abs());
            }
        }
        assert!(stalled_at.is_some_and(|s| s < 500), "never stalled");
        let peak = |s: &[f64]| s.iter().copied().fold(0.0, f64::max);
        let (early, late) = (peak(&shaft[..500]), peak(&shaft[shaft.len() - 500..]));
        assert!(late < 0.3 * early, "not decaying: {early:.0} then {late:.0} N m");
        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        let idle = rig.dt.params().engine.idle_rpm;
        assert!(!out.stalled && (out.rpm - idle).abs() < 1.0, "{out:?}");
    }

    #[test]
    fn clutch_pedal_launch_slips_then_locks() {
        let p = params();
        // Wheel inertia standing in for the car: 560 kg at 0.28 m, per wheel.
        let mut rig = Rig::new(p.clone(), 0.5 * 560.0 * 0.28 * 0.28);
        rig.dt.set_lever(Some(1));
        // Pedal floored, revs up, then let it out over 2.5 s (1 s through
        // the bite range).
        let mut out = DrivetrainOutput::default();
        for i in 0..4000 {
            let t = f64::from(i) * 1e-3;
            let pedal = if t < 0.5 { 1.0 } else { (1.0 - (t - 0.5) / 2.5).max(0.0) };
            let throttle = if t < 0.5 { 0.3 } else { 0.6 };
            out = rig.step(throttle, Some(pedal), [0.0; 2], 1e-3);
            // Bogs down as it bites, but does not stall.
            assert!(!out.stalled && out.rpm > 700.0, "bogged to {} rpm at {t:.2} s", out.rpm);
        }
        assert!(out.clutch_slip_rpm.abs() < 1.0, "slip {}", out.clutch_slip_rpm);
        assert!(rig.omegas[0] > 5.0, "moving at {} rad/s", rig.omegas[0]);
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

    /// Left wheel in the air (no load), right wheel held by the road.
    fn one_wheel_off(lsd: Option<LsdParams>) -> (DrivetrainOutput, [f64; 2]) {
        let mut p = params();
        p.lsd = lsd;
        let mut rig = Rig::new(p, 0.6);
        let mut out = DrivetrainOutput::default();
        for _ in 0..300 {
            // The road side carries a viscous road load.
            let road = 200.0 * rig.omegas[1];
            out = rig.step(0.5, None, [0.0, road], 1e-3);
        }
        (out, rig.omegas)
    }

    #[test]
    fn open_diff_spins_the_unloaded_wheel() {
        let (out, w) = one_wheel_off(None);
        assert_eq!(out.lsd_torque, 0.0);
        assert_eq!(out.wheel_torques[0], out.wheel_torques[1]);
        assert!(w[0] > 10.0 * w[1].abs().max(0.1), "left {} vs right {}", w[0], w[1]);
    }

    #[test]
    fn lsd_moves_torque_to_the_gripping_wheel_up_to_its_capacity() {
        let lsd = LsdParams { preload: 40.0, power_ramp: 0.3, coast_ramp: 0.2 };
        let (out, _) = one_wheel_off(Some(lsd.clone()));
        let capacity = lsd.preload + lsd.power_ramp * out.shaft_torque.abs();
        assert!(out.shaft_torque > 0.0);
        // Slipping: transfer at capacity, towards the slower (right) wheel.
        assert!((out.lsd_torque + capacity).abs() < 1e-9, "{} vs {capacity}", out.lsd_torque);
        assert!(out.wheel_torques[1] - out.wheel_torques[0] > 0.99 * 2.0 * capacity);
        // A locked LSD with equal loads keeps both wheels together.
        let mut p = params();
        p.lsd = Some(LsdParams { preload: 1000.0, ..lsd });
        let mut rig = Rig::new(p, 0.6);
        for _ in 0..500 {
            rig.step(0.5, None, [0.0, 50.0], 1e-3);
        }
        assert!((rig.omegas[0] - rig.omegas[1]).abs() < 1e-9, "{:?}", rig.omegas);
    }
}
