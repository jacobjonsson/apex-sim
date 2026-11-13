//! Engine with starter motor, clutch, gearbox (sequential or H-pattern, with
//! reverse) with its own input-shaft inertia, compliant driveline with
//! losses, and an open or limited-slip differential on two half-shafts.
//!
//! # Layout and state
//!
//! ```text
//!   starter -- engine (Ie) -- clutch -- input shaft (Ii) -- dogs, ratio G,
//!       efficiency eta -- gear node (Ig) -- differential
//!       -- left / right half-shaft (k/2, c/2 each) -- wheels (Iw each)
//! ```
//!
//! Speeds are referred to the differential carrier: the gear node turns at
//! `wg`, the carrier at the mean wheel speed `wm = (wl + wr) / 2`. Each
//! half-shaft (with its CV joints; gearbox-shaft compliance lumped in) is a
//! torsional spring-damper from its side gear to its wheel, with its own
//! twist. The common-mode twist `theta = (theta_l + theta_r) / 2` carries the
//! shaft torque `Ts = k theta + c (wg - wm)` into the differential (`k`, `c`
//! are both shafts together, as before the split). The gear node is the
//! gearbox output, crown wheel, differential and the shafts' own inertia.
//!
//! # Solving a step
//!
//! The clutch is a Coulomb friction coupling and the springs are integrated
//! implicitly (backward Euler on the twists), so the whole driveline is
//! solved in closed form each step, stable at any step size and without
//! chatter:
//!
//! 1. In gear the input shaft turns with the gear node (`G wg`), so its
//!    inertia joins the gear node's as `Ig + G^2 Ii`. With the clutch torque
//!    `Tc` as the only unknown, the end-of-step shaft torque is linear in it:
//!    `Ts = A + B Gf Tc`, where `Gf` is the torque ratio (`G eta` when the
//!    engine drives, `G / eta` on the overrun).
//! 2. The torque that makes the clutch slip `we - G wg` exactly zero by the
//!    end of the step is then linear too. If the clutch can carry it, it is
//!    locked; otherwise it slips at its capacity. In neutral the clutch
//!    couples the engine to the free input shaft instead, solved the same
//!    way.
//! 3. The differential: with massless side gears, an open differential puts
//!    the same torque `Ts / 2` on both shafts, so the two shafts only differ
//!    in twist when something acts across the side gears. A limited-slip
//!    differential does: its clutch packs lock the side gears together (the
//!    transfer that holds them, through the shafts' springs, clamped to the
//!    locking capacity `preload + ramp |Ts|`) and the shafts wind up against
//!    each other when the wheels turn at different speeds.
//!
//! Road loads and brakes are the wheels' own business: the solve uses the
//! road load torques from this step's contact, and the brake clamp acts when
//! the wheels integrate. The twists are updated afterwards from the wheels'
//! actual new speeds ([`Drivetrain::integrate_twist`]).
//!
//! The lowest driveline mode is the "shunt": the engine (reflected through
//! the gearbox, `(Ie + Ii) G^2`) bouncing on the driveline spring against
//! the road-held wheels, ~5.5 Hz in first gear and ~14 Hz in fourth with the
//! placeholder car. Tip-in and tip-out excite it.
//!
//! # Transmission losses
//!
//! A load-dependent mesh efficiency `eta` (power flowing either way loses the
//! same fraction) and a speed-dependent drag at the gear node (oil churning,
//! bearings, seals), `a + b |wg|`, present in neutral too. A free input
//! shaft (neutral) has its own small drag; in gear that is part of the gear
//! node's.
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
//!   clutch is disengaged or the speeds across the dogs (input shaft against
//!   the gear node) already match; until then it grinds in neutral
//!   (`DrivetrainOutput::grinding`). Reverse (a sliding idler) only goes in
//!   nearly stopped. No aids.
//!
//! When the dogs go in, the input shaft is snapped to the new gear's speed:
//! an exact momentum exchange with the gear node
//! (`wg' = (Ig wg + G Ii wi) / (Ig + G^2 Ii)`), so an unmatched engagement
//! kicks the driveline (`DrivetrainOutput::dog_impulse`) and rings the
//! shafts. With the clutch pressed the input shaft keeps its own speed
//! (spinning down on its drag): a blip does nothing for the dogs then.
//!
//! The clutch is the pedal when one is mapped (with a bite range over the
//! pedal travel), otherwise an automatic clutch engaged by engine speed,
//! like a centrifugal launch clutch.
//!
//! # Stall and starting
//!
//! An engine dragged below ~30 % of idle dies and stays dead (no fuel, no
//! idle governor). The starter motor ([`Drivetrain::set_starter`], held)
//! cranks it with a DC-motor torque falling linearly to zero at its free
//! speed (an overrunning clutch above that); above the firing speed the
//! engine catches and its idle governor takes it up to idle. With
//! auto-start (on by default, [`Drivetrain::set_auto_start`]) the starter
//! cranks by itself while the engine is dead and the clutch is free or the
//! box is in neutral, so a driver who stalls only has to press the clutch
//! or select neutral. Pressing the starter in gear with the clutch engaged
//! turns the car on the starter, as a real one does. A dead engine also
//! bump-starts if the wheels drag it back above half idle.
//!
//! Known simplifications: no compression pulses while cranking; the input
//! shaft's inertia in gear is reflected without the mesh losses; the two
//! half-shafts are equal (no unequal-length shafts), and the side gears and
//! spider gears have no inertia.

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
    pub starter: StarterParams,
}

/// Starter motor, referred to the crank (through its pinion and the ring
/// gear): a DC motor whose torque falls linearly with speed.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StarterParams {
    /// Torque at the crank with the motor stalled [N m].
    pub torque: f64,
    /// Crank speed where the motor's torque has fallen to zero [rpm]; its
    /// overrunning clutch lets the engine run away from it above.
    pub free_rpm: f64,
    /// Crank speed above which a cranked engine catches and runs [rpm].
    pub fire_rpm: f64,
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
    /// Clutch driven plate, input shaft and the gears it turns, at the input
    /// shaft [kg m^2]. Free of the engine when the clutch is pressed, free of
    /// the wheels in neutral.
    pub input_inertia: f64,
    /// Spin losses of the free input shaft (neutral): a + b * |omega|
    /// [N m, N m s/rad]. In gear they are part of `driveline.drag`.
    pub input_drag: [f64; 2],
}

/// Gearbox output to the wheels, referred to the differential carrier.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DrivelineParams {
    /// Gearbox output, crown wheel, differential and shafts [kg m^2].
    pub inertia: f64,
    /// Torsional stiffness of the two half-shafts together, with their
    /// joints and the gearbox shafts' compliance [N m/rad]; each shaft has
    /// half.
    pub stiffness: f64,
    /// Torsional damping of the two half-shafts together [N m s/rad]; each
    /// shaft has half.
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
    /// Combustion (or, dead, friction) torque at the crank [N m], without
    /// the starter's.
    pub engine_torque: f64,
    /// Starter motor torque at the crank [N m]; 0 when not cranking.
    pub starter_torque: f64,
    pub clutch_torque: f64,
    /// Engine speed minus gearbox input speed [rpm]; 0 when locked.
    pub clutch_slip_rpm: f64,
    /// Gearbox input shaft speed [rpm].
    pub input_rpm: f64,
    /// Angular impulse the dogs put into the gear node when a gear went in
    /// this step [N m s at the carrier]: positive when the input shaft was
    /// faster than the new gear wanted. 0 on other steps.
    pub dog_impulse: f64,
    /// Driveline (shaft) torque into the differential [N m at the carrier].
    pub shaft_torque: f64,
    /// Drive torque to the left and right driven wheels [N m]: each
    /// half-shaft's torque.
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
    /// The engine is dead (dragged down by the clutch); the starter brings
    /// it back (by itself with auto-start once the clutch is pressed or the
    /// box is in neutral), or a bump start.
    pub stalled: bool,
    /// The starter motor is engaged this step.
    pub cranking: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Shift {
    target: i32,
    up: bool,
    remaining: f64,
}

/// What the engine is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EngineState {
    Running,
    /// Caught while cranking (fuel and idle governor on), not yet up to
    /// half idle. Does not stall on the way up.
    Starting,
    /// Dead: no fuel, no idle governor.
    Stalled,
}

#[derive(Debug, Clone)]
pub struct Drivetrain {
    params: DrivetrainParams,
    /// Engine speed [rad/s].
    omega: f64,
    /// Gearbox input shaft speed [rad/s]; `G` times the gear node's in gear.
    input_omega: f64,
    /// Gear node (gearbox output) speed, referred to the carrier [rad/s].
    gear_node_omega: f64,
    /// Common-mode half-shaft twist at the carrier, (left + right) / 2 [rad].
    twist: f64,
    /// Differential-mode half-shaft twist, (left - right) / 2 [rad].
    twist_diff: f64,
    /// Limited-slip transfer last step and whether it held the side gears
    /// together, for the differential-mode twist.
    lsd_torque: f64,
    lsd_locked: bool,
    /// Engaged gear: -1 reverse, 0 neutral.
    gear: i32,
    shift: Option<Shift>,
    /// Time since the last gear engaged [s], for the re-engagement ramp.
    since_engage: f64,
    /// H-pattern lever position, or None in sequential mode.
    lever: Option<i32>,
    /// Clutch torque last step, to pick the power direction for losses.
    last_clutch_torque: f64,
    engine: EngineState,
    /// Starter button held.
    starter: bool,
    /// Crank a dead engine by itself once the clutch is free or in neutral.
    auto_start: bool,
}

impl Drivetrain {
    /// Engine idling, first gear selected (the automatic clutch is open at
    /// idle, so the car does not creep), auto-start on.
    pub fn new(params: DrivetrainParams) -> Self {
        let omega = params.engine.idle_rpm * RPM_TO_RAD_S;
        Self {
            params,
            omega,
            input_omega: 0.0,
            gear_node_omega: 0.0,
            twist: 0.0,
            twist_diff: 0.0,
            lsd_torque: 0.0,
            lsd_locked: false,
            gear: 1,
            shift: None,
            since_engage: f64::INFINITY,
            lever: None,
            last_clutch_torque: 0.0,
            engine: EngineState::Running,
            starter: false,
            auto_start: true,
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

    /// Gearbox input shaft speed [rpm].
    pub fn input_rpm(&self) -> f64 {
        self.input_omega / RPM_TO_RAD_S
    }

    /// Common-mode driveline twist at the carrier [rad]: the mean of the two
    /// half-shafts'.
    pub fn twist(&self) -> f64 {
        self.twist
    }

    /// Twist of the left and right half-shafts [rad].
    pub fn twists(&self) -> [f64; 2] {
        [self.twist + self.twist_diff, self.twist - self.twist_diff]
    }

    /// The engine is dead (see [`DrivetrainOutput::stalled`]).
    pub fn stalled(&self) -> bool {
        self.engine == EngineState::Stalled
    }

    /// Starter button, held: set every step (true while pressed).
    pub fn set_starter(&mut self, pressed: bool) {
        self.starter = pressed;
    }

    /// Auto-start (default on): a dead engine is cranked by itself whenever
    /// the clutch is free or the box is in neutral. Off: only the starter
    /// button (or a bump start) brings it back.
    pub fn set_auto_start(&mut self, on: bool) {
        self.auto_start = on;
    }

    pub fn auto_start(&self) -> bool {
        self.auto_start
    }

    /// Place the engine in the gear that suits `carrier_omega` (as if the car
    /// had been driving): highest gear above ~3500 rpm, else first. Relaxes
    /// the driveline and runs the engine. Keeps the H-pattern lever mode,
    /// with the lever moved to that gear.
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
        self.input_omega = carrier_omega * self.params.overall_ratio(gear);
        self.twist = 0.0;
        self.twist_diff = 0.0;
        self.lsd_torque = 0.0;
        self.lsd_locked = false;
        self.last_clutch_torque = 0.0;
        self.engine = EngineState::Running;
        if self.lever.is_some() {
            self.lever = Some(gear);
        }
        let idle = self.params.engine.idle_rpm * RPM_TO_RAD_S;
        self.omega = self.input_omega.max(idle);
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
        // Clutch engaged: the input shaft turns with the engine, and the
        // dogs only go in with the speeds across them matched.
        let across = self.input_omega - self.params.overall_ratio(target) * self.gear_node_omega;
        across.abs() < DOG_MATCH_RPM * RPM_TO_RAD_S
    }

    /// The dogs of the (new) current gear go in: the input shaft and the
    /// gear node exchange momentum so that the input turns at `G wg`.
    /// Returns the angular impulse into the gear node [N m s].
    fn engage_dogs(&mut self) -> f64 {
        let g = self.params.overall_ratio(self.gear);
        let ii = self.params.gearbox.input_inertia;
        let ig = self.params.driveline.inertia;
        let wg = (ig * self.gear_node_omega + g * ii * self.input_omega) / (ig + g * g * ii);
        let impulse = ig * (wg - self.gear_node_omega);
        self.gear_node_omega = wg;
        self.input_omega = g * wg;
        impulse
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
        apex_core::profile_scope!("drivetrain step");
        let mut grinding = false;

        // Gear selection.
        let before = self.gear;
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
        let dog_impulse = if self.gear != NEUTRAL && self.gear != before { self.engage_dogs() } else { 0.0 };

        let p = &self.params;
        let idle = p.engine.idle_rpm * RPM_TO_RAD_S;
        let in_gear = self.gear != NEUTRAL;
        let g = p.overall_ratio(self.gear);

        // Clutch capacity: the pedal, or the automatic clutch by speed.
        let engagement = match clutch_pedal {
            Some(pedal) => p.pedal_engagement(pedal),
            None => {
                let [lo, hi] = p.clutch.auto_engage_rpm;
                let driving = (self.omega.max(self.input_omega) / RPM_TO_RAD_S - lo) / (hi - lo);
                smoothstep(driving.clamp(0.0, 1.0))
            }
        };
        let ramp = if p.gearbox.engage_time > 0.0 { (self.since_engage / p.gearbox.engage_time).min(1.0) } else { 1.0 };
        let capacity = p.clutch.max_torque * engagement * ramp;
        let clutch_free = !in_gear || capacity <= DOG_FREE_ENGAGEMENT * p.clutch.max_torque;

        // Starter: held, or by itself (auto-start) while the engine is not
        // running and nothing holds it.
        let cranking = self.starter || (self.auto_start && self.engine != EngineState::Running && clutch_free);
        let st = &p.engine.starter;
        let starter_torque =
            if cranking { st.torque * (1.0 - self.omega / (st.free_rpm * RPM_TO_RAD_S)).clamp(0.0, 1.0) } else { 0.0 };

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
        let engine_torque = if self.engine == EngineState::Stalled {
            // Dead engine: friction only, smoothed through zero speed.
            -friction * (self.omega / DRAG_SMOOTHING).tanh()
        } else {
            th * (p.full_throttle_torque(rpm) + friction) - friction
        };
        let crank_torque = engine_torque + starter_torque;

        // Driveline, implicit in the spring: with the gearbox torque at the
        // gear node Tg, the end-of-step shaft torque is Ts = a + b Tg. In
        // gear the input shaft rides on the gear node.
        let d = &p.driveline;
        let ie = p.engine.inertia;
        let ii = p.gearbox.input_inertia;
        let ig = if in_gear { d.inertia + g * g * ii } else { d.inertia };
        let iw2 = 2.0 * wheel_inertia;
        let wg = self.gear_node_omega;
        let wm = 0.5 * (wheel_omegas[0] + wheel_omegas[1]);
        let lsum = load_torques[0] + load_torques[1];
        let drag = (d.drag[0] + d.drag[1] * wg.abs()) * (wg / DRAG_SMOOTHING).tanh();
        let kk = d.stiffness * dt + d.damping;
        let den = 1.0 + kk * dt * (1.0 / ig + 1.0 / iw2);
        let a = (d.stiffness * self.twist + kk * (wg - wm) + kk * dt * (lsum / iw2 - drag / ig)) / den;
        let b = kk * dt / (ig * den);

        let mut out = DrivetrainOutput {
            gear: self.gear,
            engine_torque,
            starter_torque,
            dog_impulse,
            limiter,
            grinding,
            cranking,
            ..Default::default()
        };
        let mut input_drag = 0.0;
        let (clutch, tg) = if in_gear {
            // Torque that brings the clutch slip to exactly zero this step,
            // for a torque ratio gf:
            //   s0/dt + Te/Ie + G (a + drag)/Ig = Tc [1/Ie + G gf (1 - b)/Ig]
            let slip = self.omega - g * wg;
            let lock = |gf: f64| {
                (slip / dt + crank_torque / ie + g * (a + drag) / ig) / (1.0 / ie + g * gf * (1.0 - b) / ig)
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
        } else {
            // Neutral: the clutch couples the engine to the free input
            // shaft, which only has its own drag.
            let wi = self.input_omega;
            let [da, db] = p.gearbox.input_drag;
            input_drag = (da + db * wi.abs()) * (wi / DRAG_SMOOTHING).tanh();
            let lock = ((self.omega - wi) / dt + crank_torque / ie + input_drag / ii) / (1.0 / ie + 1.0 / ii);
            (lock.clamp(-capacity, capacity), 0.0)
        };
        let shaft = a + b * tg;
        self.gear_node_omega = wg + (tg - shaft - drag) / ig * dt;
        self.omega += (crank_torque - clutch) / ie * dt;
        self.input_omega = if in_gear { g * self.gear_node_omega } else { self.input_omega + (clutch - input_drag) / ii * dt };
        self.last_clutch_torque = clutch;
        out.clutch_slip_rpm = (self.omega - self.input_omega) / RPM_TO_RAD_S;
        if in_gear {
            out.loss_power = (clutch * g - tg) * self.gear_node_omega;
        }
        out.loss_power += drag * self.gear_node_omega + input_drag * self.input_omega;

        // Differential: equal split, plus a limited-slip transfer that holds
        // the side gears together through the half-shafts' springs this
        // step, up to its capacity. Per shaft: stiffness k/2, damping c/2.
        let (ks, cs) = (0.5 * d.stiffness, 0.5 * d.damping);
        let kks = ks * dt + cs;
        let (lsd, locked) = p.lsd.as_ref().map_or((0.0, false), |l| {
            let ramp = if shaft >= 0.0 { l.power_ramp } else { l.coast_ramp };
            let capacity = l.preload + ramp * shaft.abs();
            let half_speed = 0.5 * (wheel_omegas[0] - wheel_omegas[1]);
            let half_load = 0.5 * (load_torques[0] - load_torques[1]);
            let hold = (ks * self.twist_diff + kks * (dt * half_load / wheel_inertia - half_speed))
                / (1.0 + kks * dt / wheel_inertia);
            (hold.clamp(-capacity, capacity), hold.abs() <= capacity)
        });
        self.lsd_torque = lsd;
        self.lsd_locked = locked;

        out.clutch_torque = clutch;
        out.shaft_torque = shaft;
        out.lsd_torque = lsd;
        out.wheel_torques = [0.5 * shaft + lsd, 0.5 * shaft - lsd];

        // Engine state. Dies when dragged below 30 % of idle; a dead engine
        // being cranked catches above the firing speed and runs once it is
        // past half idle (or bump-starts there).
        let w = self.omega;
        let fire = st.fire_rpm * RPM_TO_RAD_S;
        self.engine = match self.engine {
            EngineState::Running if w < 0.3 * idle => EngineState::Stalled,
            EngineState::Stalled | EngineState::Starting if w > 0.5 * idle => EngineState::Running,
            EngineState::Stalled if cranking && w >= fire => EngineState::Starting,
            EngineState::Starting if !cranking && w < fire => EngineState::Stalled,
            state => state,
        };
        out.stalled = self.engine == EngineState::Stalled;
        out.rpm = self.rpm();
        out.input_rpm = self.input_rpm();
        out
    }

    /// Advance the half-shaft twists with the driven wheels' speeds after
    /// they have integrated this step (implicit: the gear node is already at
    /// its end-of-step speed).
    pub fn integrate_twist(&mut self, wheel_omegas: [f64; 2], dt: f64) {
        apex_core::profile_scope!("drivetrain twist");
        let wm = 0.5 * (wheel_omegas[0] + wheel_omegas[1]);
        self.twist += (self.gear_node_omega - wm) * dt;
        // Differential mode: side gears held together by the LSD, or the
        // shafts carrying exactly the transfer (an open differential: none,
        // so the two shafts stay equally wound).
        let d = &self.params.driveline;
        let (ks, cs) = (0.5 * d.stiffness, 0.5 * d.damping);
        self.twist_diff = if self.lsd_locked {
            self.twist_diff - 0.5 * (wheel_omegas[0] - wheel_omegas[1]) * dt
        } else {
            (self.lsd_torque * dt + cs * self.twist_diff) / (ks * dt + cs)
        };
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
        let inertia = (p.engine.inertia + p.gearbox.input_inertia) * g * g + d.inertia;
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
        // Placeholder car: ~5.5 Hz in first, ~14 Hz in fourth.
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

    /// First gear, wheels held by the road, pedal let straight out at idle
    /// until the engine has been dead for 4 s.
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

    /// Steps (1 ms) until the engine runs within 4 % of idle (the governor
    /// droops ~25 rpm), with the first step it was cranked and the first it
    /// ran.
    fn restart(rig: &mut Rig, pedal: f64) -> (usize, usize, usize) {
        let idle = rig.dt.params().engine.idle_rpm;
        let (mut cranked, mut fired) = (None, None);
        for i in 0..3000 {
            let out = rig.step(0.0, Some(pedal), [0.0; 2], 1e-3);
            if out.cranking && cranked.is_none() {
                cranked = Some(i);
                // Stalled motor torque at a standstill engine.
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
        // The engine dies and stays dead until the clutch is pressed. The
        // driveline wound up by the stall rings down (only its own damper
        // here) instead of being kicked by restarts.
        let (mut rig, shaft) = stalled_in_first();
        let peak = |s: &[f64]| s.iter().copied().fold(0.0, f64::max);
        let (early, late) = (peak(&shaft[..500]), peak(&shaft[shaft.len() - 500..]));
        assert!(late < 0.3 * early, "not decaying: {early:.0} then {late:.0} N m");
        // Clutch pressed: auto-start cranks it on the starter (no longer an
        // instant jump to idle): fires within ~0.1 s, idles within ~0.5 s.
        let (cranked, fired, idling) = restart(&mut rig, 1.0);
        assert_eq!(cranked, 0, "auto-start cranks at once");
        assert!((5..150).contains(&fired), "fired after {fired} ms");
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
        // Starter held until it runs, released, and it idles.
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
        // Released too early (below the firing speed): it stays dead.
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
    fn starter_cranking_speed_follows_the_motor_line() {
        // The motor's torque falls linearly with crank speed to zero at its
        // free speed, and nothing above (overrunning clutch).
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
        // Wheels free now: 560 kg of car on them.
        rig.inertia = 0.5 * 560.0 * 0.28 * 0.28;
        rig.omegas = [0.0; 2];
        rig.dt.set_auto_start(false);
        rig.dt.set_starter(true);
        let mut out = DrivetrainOutput::default();
        for _ in 0..200 {
            out = rig.step(0.0, Some(0.0), [0.0; 2], 1e-3);
        }
        assert!(out.cranking && out.shaft_torque > 100.0, "{out:?}");
        assert!(rig.omegas[0] > 0.1, "wheels at {} rad/s", rig.omegas[0]);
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
        // A locked LSD with unequal loads keeps both wheels together once
        // the half-shafts have wound up against each other by the load
        // difference (each shaft k/2).
        let mut p = params();
        p.lsd = Some(LsdParams { preload: 1000.0, ..lsd });
        let ks = 0.5 * p.driveline.stiffness;
        let mut rig = Rig::new(p, 0.6);
        let mut out = DrivetrainOutput::default();
        for _ in 0..3000 {
            out = rig.step(0.5, None, [0.0, 50.0], 1e-3);
        }
        assert!((rig.omegas[0] - rig.omegas[1]).abs() < 1e-3, "{:?}", rig.omegas);
        assert!((out.lsd_torque + 25.0).abs() < 0.1, "transfer {}", out.lsd_torque);
        let [l, r] = rig.dt.twists();
        assert!(((l - r) * ks - 2.0 * out.lsd_torque).abs() < 0.5, "twists {l} {r}: {} N m", (l - r) * ks);
    }

    #[test]
    fn open_diff_winds_both_half_shafts_alike() {
        // One wheel in the air, the other on the road: the torques and the
        // twists stay equal on both sides, whatever the wheel speeds do.
        let mut rig = Rig::new(params(), 0.6);
        for _ in 0..300 {
            let road = 200.0 * rig.omegas[1];
            let out = rig.step(0.5, None, [0.0, road], 1e-3);
            assert_eq!(out.wheel_torques[0], out.wheel_torques[1]);
            let [l, r] = rig.dt.twists();
            assert_eq!(l, r);
            assert_eq!(l, rig.dt.twist());
        }
        assert!(rig.dt.twist() > 0.0);
    }

    #[test]
    fn locked_lsd_winds_the_half_shafts_up_in_a_turn_until_it_slips() {
        // Rear wheels held by the road at different speeds (a left turn: the
        // right wheel outside), gear node driven: the side gears are held
        // together, so the shafts wind up in opposite directions at the
        // speed difference, until the transfer reaches the capacity; then
        // the LSD slips and the twist difference holds at capacity / (k/2).
        let mut p = params();
        let lsd = LsdParams { preload: 150.0, power_ramp: 0.0, coast_ramp: 0.0 };
        p.lsd = Some(lsd.clone());
        let ks = 0.5 * p.driveline.stiffness;
        for h in [1e-3, 1.0 / 360.0] {
            let mut rig = Rig::new(p.clone(), 1e9);
            rig.dt.set_lever(Some(NEUTRAL));
            rig.omegas = [30.0, 30.3];
            rig.dt.gear_node_omega = 30.15;
            let mut first_slip = None;
            let mut out = DrivetrainOutput::default();
            for i in 0..(1.0 / h) as usize {
                out = rig.step(0.0, None, [0.0; 2], h);
                // Inner (left) wheel slower: torque moves to it.
                assert!(out.lsd_torque >= -1e-9, "{out:?}");
                if out.lsd_torque >= lsd.preload - 1e-9 && first_slip.is_none() {
                    first_slip = Some(i as f64 * h);
                }
            }
            // Twist difference rate 0.3 rad/s: capacity after 2 * 150 / (6000 * 0.3) s.
            let expected = 2.0 * lsd.preload / (ks * 0.3);
            let t = first_slip.expect("never slipped");
            assert!((t / expected - 1.0).abs() < 0.05, "h {h}: slipped at {t:.4} s vs {expected:.4}");
            assert!((out.lsd_torque - lsd.preload).abs() < 1e-9);
            let [l, r] = rig.dt.twists();
            assert!(l > 0.0 && r < 0.0, "opposite wind-up: {l} {r}");
            assert!((ks * (l - r) / 2.0 - lsd.preload).abs() < 1.0, "h {h}: {} N m", ks * (l - r) / 2.0);
        }
    }

    #[test]
    fn dogs_exchange_momentum_with_the_input_shaft() {
        // Third at 4500 rpm, clutch floored, lever straight to second: the
        // free input shaft (at third's speed) is snapped up to second's, so
        // the gear node is pulled back: Ig wg + G Ii wi is conserved.
        let mut rig = in_third();
        let p = rig.dt.params().clone();
        let (ig, ii, g2) = (p.driveline.inertia, p.gearbox.input_inertia, p.overall_ratio(2));
        rig.step(0.0, Some(1.0), [0.0; 2], 1e-3); // clutch out, still in third
        let (wg, wi) = (rig.dt.gear_node_omega, rig.dt.input_omega);
        rig.dt.set_lever(Some(2));
        let expected = (ig * wg + g2 * ii * wi) / (ig + g2 * g2 * ii);
        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        assert_eq!(out.gear, 2);
        assert!((out.dog_impulse - ig * (expected - wg)).abs() < 1e-9, "{} vs {}", out.dog_impulse, ig * (expected - wg));
        // Input slower than second wants: the dogs pull the driveline back.
        assert!(out.dog_impulse < -0.5, "{out:?}");
        assert!((out.input_rpm - g2 * rig.dt.gear_node_omega / RPM_TO_RAD_S).abs() < 1e-9);
    }

    /// Peak |shaft torque| over 0.3 s after a 3 -> 2 lever move with the
    /// clutch floored and the input shaft at `input_rpm` (None: matched to
    /// second), at step `h`.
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
        // ~1600 rpm short at the input: a ~1 kN m shaft spike.
        assert!(kick > 500.0 && impulse < -0.5, "{kick:.0} N m, {impulse:.2} N m s");
        // Same impulse at 360 Hz; the ~34 Hz ring it starts is damped more
        // by the implicit step there (peak 811 vs 944 N m).
        let (coarse, coarse_impulse) = crunch(Some(4500.0), 1.0 / 360.0);
        assert!((coarse / kick - 1.0).abs() < 0.2, "{coarse:.0} vs {kick:.0} N m");
        assert!((coarse_impulse / impulse - 1.0).abs() < 1e-3, "{coarse_impulse} vs {impulse} N m s");
    }

    #[test]
    fn free_input_shaft_keeps_its_speed_with_the_clutch_pressed() {
        // Neutral, clutch floored: a blip revs the engine but not the input
        // shaft, which only spins down on its drag.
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
        // d omega / dt = -(a + b omega) / Ii, exactly exponential.
        let tau = p.gearbox.input_inertia / db;
        let expected = (w0 + da / db) * (-0.2 / tau).exp() - da / db;
        let wi = out.input_rpm * RPM_TO_RAD_S;
        assert!((wi / expected - 1.0).abs() < 2e-3, "{wi} vs {expected}");
        // Clutch let in, in neutral: the input shaft is taken up to the
        // engine.
        for _ in 0..200 {
            out = rig.step(0.2, Some(0.0), [0.0; 2], 1e-3);
        }
        assert!(out.clutch_slip_rpm.abs() < 1.0, "{out:?}");
    }
}
