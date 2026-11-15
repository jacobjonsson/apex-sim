//! Engine with starter motor, clutch, gearbox (sequential or H-pattern, with
//! reverse) with its own input-shaft inertia, compliant driveline with
//! losses, and an open or limited-slip differential on two half-shafts per
//! driven axle: rear-, front- or all-wheel drive, the last through a centre
//! differential or coupling.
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
//! # Drive layouts
//!
//! `driveline.layout` ([`DriveLayout`]) picks the driven axle: the rear (the
//! default) or the front, each as above with `[driveline]`'s shafts and
//! `[lsd]`; or both (all-wheel drive):
//!
//! ```text
//!   gear node (Ig) -- centre differential, front share s, locking clutch
//!       and/or viscous coupling across its outputs
//!       -- front output (kf, cf) -- front differential ([front_lsd]) -- FL, FR
//!       -- rear output  (k, c)   -- rear differential ([lsd])        -- RL, RR
//! ```
//!
//! The centre differential ([`CentreDiffParams`]) is massless, like the side
//! gears: open, it puts `s Tin` on the front output and `(1 - s) Tin` on the
//! rear, with its carrier at `wg = s uf + (1 - s) ur` (power balance), where
//! `uf`, `ur` are its output speeds; each output drives its axle's
//! differential through that axle's spring-damper (propshaft and both
//! half-shafts lumped, as `k` above), so the two outputs wind up
//! independently. A clutch pack (`preload + ramp |Tin|`) and/or a viscous
//! coupling (`viscous (ur - uf)`) across the outputs move a torque `X` to
//! the slower axle: front `s Tin + X`, rear `(1 - s) Tin - X`. `s = 0` with
//! a coupling is a rear-driven car whose front axle joins in only through
//! it (a Haldex-type on-demand coupling); `locked` is a solid centre. The
//! front axle's final drive can differ from the rear's by `front_ratio`
//! (front / rear), so that axles on different tire sizes turn together:
//! its speeds, torques and inertias are referred through it to the rear's
//! carrier for the solve (`u = front_ratio * u_front`), its own
//! differential and shafts work in its own frame.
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
//! All-wheel drive adds the centre differential between steps 1 and 3. Each
//! axle's end-of-step output speed is linear in its torque (`u = alpha +
//! beta T`, from its wheels' inertia and its spring), so the centre's
//! input torque `Tin` is again `A + B Gf Tc` for a given state of its
//! locking clutch: held (the outputs turning together, `X` whatever that
//! takes) or slipping (`X` at the clutch's capacity, plus the viscous
//! coupling's share, implicit in the speed difference). The step first
//! solves it held; if the transfer that takes exceeds the capacity
//! (evaluated at that `Tin`) it solves again slipping, with `X` at the
//! capacity towards the slower axle. Massless outputs have no speed to
//! overshoot, so the choice is exact each step: no chatter. Each axle's
//! differential then splits its own torque as in step 3.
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
//! Without fuel ([`Drivetrain::set_fuel_supply`], the car's tank run dry)
//! the engine dies at once and neither the starter nor a bump start brings
//! it back; auto-start does not crank it.
//!
//! Known simplifications: no compression pulses while cranking; the input
//! shaft's inertia in gear is reflected without the mesh losses; the two
//! half-shafts are equal (no unequal-length shafts, so no torque steer from
//! unequal shaft angles), and the side gears, spider gears and the centre
//! differential have no inertia; the two wheels on an axle have equal
//! inertia.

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

fn one() -> f64 {
    1.0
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

/// Which axles the gearbox drives (`driveline.layout` in a car file).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum DriveLayout {
    /// Rear-wheel drive (the default).
    #[default]
    Rear,
    /// Front-wheel drive: the steered wheels.
    Front,
    /// All-wheel drive through a centre differential or coupling
    /// (`[centre_diff]`, [`CentreDiffParams`]).
    All,
}

impl DriveLayout {
    /// Whether each corner is driven, [FL, FR, RL, RR] (`crate::car::FL`..).
    pub fn driven(self) -> [bool; 4] {
        [0, 1, 2, 3].map(|i| self.drives(i / 2))
    }

    /// The driven corners, in [FL, FR, RL, RR] order.
    pub fn corners(self) -> &'static [usize] {
        match self {
            Self::Rear => &[2, 3],
            Self::Front => &[0, 1],
            Self::All => &[0, 1, 2, 3],
        }
    }

    /// Whether `axle` (0 front, 1 rear) is driven.
    pub fn drives(self, axle: usize) -> bool {
        match self {
            Self::Rear => axle == 1,
            Self::Front => axle == 0,
            Self::All => true,
        }
    }

    /// As in a car file: "rear", "front" or "all".
    pub fn name(self) -> &'static str {
        match self {
            Self::Rear => "rear",
            Self::Front => "front",
            Self::All => "all",
        }
    }
}

/// Gearbox output to the wheels, referred to the differential carrier.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DrivelineParams {
    /// Driven axle(s); absent = rear.
    #[serde(default)]
    pub layout: DriveLayout,
    /// Gearbox output, crown wheel, differential(s) and shafts [kg m^2].
    pub inertia: f64,
    /// Torsional stiffness of the driven axle's two half-shafts together,
    /// with their joints and the gearbox shafts' compliance [N m/rad]; each
    /// shaft has half. All-wheel drive: the rear axle's, propshaft included
    /// (the front's is in `[centre_diff]`).
    pub stiffness: f64,
    /// Torsional damping of the same two half-shafts together [N m s/rad];
    /// each shaft has half.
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

/// All-wheel drive's centre differential (`[centre_diff]`): open with a
/// torque split, a clutch-pack lock across its outputs (as `[lsd]`, its
/// ramps on the input torque), a viscous coupling, or locked solid; any
/// combination. See the module docs.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CentreDiffParams {
    /// Share of the input torque the open differential sends to the front
    /// axle [-]: 0.5 even, 0.3-0.4 rear-biased; 0 drives only the rear
    /// unless the coupling moves torque forward (on-demand AWD).
    pub front_share: f64,
    /// Clutch-pack locking capacity `preload + ramp * |input torque|`
    /// [N m, -], ramps on power and on the overrun; absent = 0.
    #[serde(default)]
    pub preload: f64,
    #[serde(default)]
    pub power_ramp: f64,
    #[serde(default)]
    pub coast_ramp: f64,
    /// Viscous coupling across the outputs: torque per rad/s of speed
    /// difference between the axles [N m s/rad]; absent = none.
    #[serde(default)]
    pub viscous: f64,
    /// A solid centre: both axles always turn together.
    #[serde(default)]
    pub locked: bool,
    /// The front axle's final drive over the rear's [-]: its overall ratio
    /// is this times the rear's. Below 1 for smaller front tires, so that
    /// both axles turn the centre's outputs together at the same road
    /// speed (front loaded rolling radius over the rear's); absent = 1.
    #[serde(default = "one")]
    pub front_ratio: f64,
    /// Torsional stiffness and damping from the centre differential to the
    /// front wheels: propshaft and both front half-shafts together
    /// [N m/rad, N m s/rad]; absent = as `[driveline]`'s.
    #[serde(default)]
    pub front_stiffness: Option<f64>,
    #[serde(default)]
    pub front_damping: Option<f64>,
}

impl CentreDiffParams {
    /// An open centre differential sending `front_share` of the torque to
    /// the front, its front shafts as `[driveline]`'s.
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
        }
    }

    /// Whether a clutch (or a solid centre) can hold the outputs together.
    fn has_clutch(&self) -> bool {
        self.locked || self.preload > 0.0 || self.power_ramp > 0.0 || self.coast_ramp > 0.0
    }

    /// Locking capacity at input torque `tin` [N m].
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
    /// The rear axle's differential (front-wheel drive: the front's, the
    /// only driven one); None = open.
    pub lsd: Option<LsdParams>,
    /// All-wheel drive: the front axle's differential; None = open.
    #[serde(default)]
    pub front_lsd: Option<LsdParams>,
    /// All-wheel drive: the centre differential (required there).
    #[serde(default)]
    pub centre_diff: Option<CentreDiffParams>,
}

/// One driven axle's half-shafts and differential.
#[derive(Debug, Clone, Copy)]
struct AxleDrive<'a> {
    /// Both half-shafts together [N m/rad, N m s/rad].
    stiffness: f64,
    damping: f64,
    lsd: Option<&'a LsdParams>,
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
                && c.front_stiffness.is_none_or(|k| k > 0.0)
                && c.front_damping.is_none_or(|c| c >= 0.0)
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
            (d.inertia > 0.0 && d.stiffness > 0.0 && d.damping >= 0.0, "driveline inertia/stiffness/damping invalid"),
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

    /// Closed-throttle friction and pumping torque at `rpm` [N m].
    pub fn friction_torque(&self, rpm: f64) -> f64 {
        let [a, b] = self.engine.friction;
        a + b * rpm.max(0.0)
    }

    /// Driven axle(s).
    pub fn layout(&self) -> DriveLayout {
        self.driveline.layout
    }

    /// The half-shafts and differential of `axle` (0 front, 1 rear) when it
    /// is driven: `[driveline]` and `[lsd]` for the driven axle (all-wheel
    /// drive: the rear), `[centre_diff]`'s front shafts and `[front_lsd]`
    /// for all-wheel drive's front.
    fn axle(&self, axle: usize) -> AxleDrive<'_> {
        let d = &self.driveline;
        match (d.layout, &self.centre_diff) {
            (DriveLayout::All, Some(c)) if axle == 0 => AxleDrive {
                stiffness: c.front_stiffness.unwrap_or(d.stiffness),
                damping: c.front_damping.unwrap_or(d.damping),
                lsd: self.front_lsd.as_ref(),
            },
            _ => AxleDrive { stiffness: d.stiffness, damping: d.damping, lsd: self.lsd.as_ref() },
        }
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
    /// Power the combustion alone puts on the crank [W]: `engine_torque`
    /// plus the friction and pumping it overcomes, times the engine speed
    /// (0 when dead, on the overrun or cut). Fuel burns in proportion to
    /// it (`CarParams::indicated_sfc`).
    pub indicated_power: f64,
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
    /// Driveline (shaft) torque into the differential [N m at the carrier];
    /// all-wheel drive: into the centre differential.
    pub shaft_torque: f64,
    /// Torque into the front and rear axles' differentials [N m]; 0 for an
    /// axle that is not driven. All-wheel drive with a `front_ratio`: the
    /// front's is `front_ratio` times its share at the centre.
    pub axle_torques: [f64; 2],
    /// Drive torque to each wheel [FL, FR, RL, RR] [N m]: each half-shaft's
    /// torque, 0 for the wheels that are not driven.
    pub wheel_torques: [f64; 4],
    /// Torque each axle's limited-slip differential moves from right to
    /// left [N m], front and rear.
    pub lsd_torque: [f64; 2],
    /// All-wheel drive: torque the centre differential's clutch and
    /// coupling move from the rear axle to the front [N m] (on top of the
    /// open split).
    pub centre_torque: f64,
    /// All-wheel drive: the centre's clutch held both axles together this
    /// step (always, locked solid).
    pub centre_locked: bool,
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

/// One driven axle's shafts and differential.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct AxleState {
    /// Common-mode half-shaft twist at the carrier, (left + right) / 2 [rad].
    twist: f64,
    /// Differential-mode half-shaft twist, (left - right) / 2 [rad].
    twist_diff: f64,
    /// Limited-slip transfer last step and whether it held the side gears
    /// together, for the differential-mode twist.
    lsd_torque: f64,
    lsd_locked: bool,
    /// Speed of what drives this axle's shafts at the end of the step
    /// [rad/s, at the carrier]: the gear node, or with all-wheel drive the
    /// centre differential's output; for the common-mode twist.
    input_omega: f64,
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
    /// Front and rear axle; only the driven ones move.
    axles: [AxleState; 2],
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
    /// Fuel reaches the engine (false: the tank is dry, it cannot run).
    fuel: bool,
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
            axles: [AxleState::default(); 2],
            gear: 1,
            shift: None,
            since_engage: f64::INFINITY,
            lever: None,
            last_clutch_torque: 0.0,
            engine: EngineState::Running,
            starter: false,
            auto_start: true,
            fuel: true,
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

    /// Common-mode twist of `axle`'s shafts at the carrier (0 front, 1
    /// rear) [rad]: the mean of its two half-shafts'; 0 when not driven.
    pub fn twist(&self, axle: usize) -> f64 {
        self.axles[axle].twist
    }

    /// Twist of each half-shaft [FL, FR, RL, RR] [rad]; 0 for the wheels
    /// that are not driven.
    pub fn twists(&self) -> [f64; 4] {
        std::array::from_fn(|i| {
            let a = &self.axles[i / 2];
            if i % 2 == 0 { a.twist + a.twist_diff } else { a.twist - a.twist_diff }
        })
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

    /// Whether fuel reaches the engine (default true). Without it the
    /// engine dies on the next step and stays dead (no start, no bump
    /// start, no auto-start cranking) until the supply is back.
    pub fn set_fuel_supply(&mut self, on: bool) {
        self.fuel = on;
    }

    /// Place the engine in the gear that suits `carrier_omega` (as if the car
    /// had been driving): highest gear above ~3500 rpm, else first. Relaxes
    /// the driveline and runs the engine (dead without fuel). Keeps the H-pattern lever mode,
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
        self.axles = [AxleState::default(); 2];
        self.last_clutch_torque = 0.0;
        self.engine = if self.fuel { EngineState::Running } else { EngineState::Stalled };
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

    /// Advance one step. `wheel_omegas`, `load_torques` and
    /// `wheel_inertias` are each wheel's [FL, FR, RL, RR] spin rate, road
    /// load torque (from [`crate::Wheel::load_torque`]) and spin inertia;
    /// only the driven wheels' are read (the two on an axle taken as equal
    /// in inertia, the left one's). Returns the drive torque to apply to each
    /// wheel this step. Call [`Self::integrate_twist`] once the wheels have
    /// integrated.
    pub fn step(
        &mut self,
        throttle: f64,
        clutch_pedal: Option<f64>,
        wheel_omegas: [f64; 4],
        load_torques: [f64; 4],
        wheel_inertias: [f64; 4],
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

        if !self.fuel {
            self.engine = EngineState::Stalled; // starved: no combustion
        }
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
        let cranking = self.starter || (self.auto_start && self.fuel && self.engine != EngineState::Running && clutch_free);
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
        let (engine_torque, indicated) = if self.engine == EngineState::Stalled {
            // Dead engine: friction only, smoothed through zero speed.
            (-friction * (self.omega / DRAG_SMOOTHING).tanh(), 0.0)
        } else {
            let indicated = th * (p.full_throttle_torque(rpm) + friction);
            (indicated - friction, indicated)
        };
        let crank_torque = engine_torque + starter_torque;

        // Driveline, implicit in the springs: with the gearbox torque at the
        // gear node Tg, the end-of-step torque into the differential(s) is
        // Ts = a + b Tg. In gear the input shaft rides on the gear node.
        let d = &p.driveline;
        let ie = p.engine.inertia;
        let ii = p.gearbox.input_inertia;
        let ig = if in_gear { d.inertia + g * g * ii } else { d.inertia };
        let wg = self.gear_node_omega;
        let drag = (d.drag[0] + d.drag[1] * wg.abs()) * (wg / DRAG_SMOOTHING).tanh();

        // The clutch for a load side Ts = a + b Tg: its torque, the
        // gearbox's at the gear node, and the free input shaft's drag.
        let (omega, input_omega, last_clutch) = (self.omega, self.input_omega, self.last_clutch_torque);
        let clutch_for = |a: f64, b: f64| -> (f64, f64, f64) {
            if in_gear {
                // Torque that brings the clutch slip to exactly zero this
                // step, for a torque ratio gf:
                //   s0/dt + Te/Ie + G (a + drag)/Ig = Tc [1/Ie + G gf (1 - b)/Ig]
                let slip = omega - g * wg;
                let lock = |gf: f64| {
                    (slip / dt + crank_torque / ie + g * (a + drag) / ig) / (1.0 / ie + g * gf * (1.0 - b) / ig)
                };
                // Efficiency depends on which way power flows (sign of Tc):
                // try last step's direction, then the other; if neither is
                // consistent the clutch torque is ~0 and so is the loss.
                let eta = d.efficiency;
                // (The engine drives when Tc has the sign of its speed; it
                // only turns backwards when stalled.)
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
                let tc = tc.clamp(-capacity, capacity);
                (tc, gf * tc, 0.0)
            } else {
                // Neutral: the clutch couples the engine to the free input
                // shaft, which only has its own drag.
                let wi = input_omega;
                let [da, db] = p.gearbox.input_drag;
                let input_drag = (da + db * wi.abs()) * (wi / DRAG_SMOOTHING).tanh();
                let lock = ((omega - wi) / dt + crank_torque / ie + input_drag / ii) / (1.0 / ie + 1.0 / ii);
                (lock.clamp(-capacity, capacity), 0.0, input_drag)
            }
        };

        // Per axle: mean wheel speed, summed road load, the two wheels'
        // inertia, and its shafts.
        let axle_in = |x: usize| {
            let (l, r) = (2 * x, 2 * x + 1);
            let wm = 0.5 * (wheel_omegas[l] + wheel_omegas[r]);
            (wm, load_torques[l] + load_torques[r], 2.0 * wheel_inertias[l], p.axle(x))
        };
        let mut axle_torques = [0.0; 2];
        let mut axle_omegas = [0.0; 2];
        let mut centre = (0.0, false);
        let (clutch, tg, input_drag, shaft) = match (d.layout, &p.centre_diff) {
            (DriveLayout::All, Some(cd)) => {
                // Each axle's output speed at the end of the step is linear
                // in its torque: u = alpha + beta T (its wheels' inertia,
                // then its spring, implicit). The front's referred to the
                // centre through its ratio rho: u = rho u_front, T_front =
                // rho T, so alpha and beta scale by rho and rho^2.
                let lin = |x: usize| {
                    let (wm, lsum, iw2, ax) = axle_in(x);
                    let kk = ax.stiffness * dt + ax.damping;
                    (wm - lsum * dt / iw2 - ax.stiffness * self.axles[x].twist / kk, dt / iw2 + 1.0 / kk)
                };
                let rho = cd.front_ratio;
                let ((alpha_f, beta_f), (alpha_r, beta_r)) = (lin(0), lin(1));
                let (alpha_f, beta_f) = (rho * alpha_f, rho * rho * beta_f);
                // Front torque s Tin + X, rear (1 - s) Tin - X, and the
                // carrier s uf + (1 - s) ur on the gear node:
                //   dd Tin + e X = r0 + Tg dt/Ig,  uf - ur = da + e Tin + f X.
                let sf = cd.front_share;
                let sr = 1.0 - sf;
                let dd = sf * sf * beta_f + sr * sr * beta_r + dt / ig;
                let e = sf * beta_f - sr * beta_r;
                let f = beta_f + beta_r;
                let r0 = wg - drag * dt / ig - sf * alpha_f - sr * alpha_r;
                let da = alpha_f - alpha_r;
                // Held (uf = ur): X = -(da + e Tin) / f.
                let held = || {
                    let m = dd - e * e / f;
                    let (a, b) = ((r0 + e * da / f) / m, dt / (ig * m));
                    let (clutch, tg, input_drag) = clutch_for(a, b);
                    let tin = a + b * tg;
                    (clutch, tg, input_drag, tin, -(da + e * tin) / f)
                };
                // Slipping: X = xc - viscous (uf - ur), xc the clutch's.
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
                    if h.4.abs() <= capacity { (h, true) } else { (slipping(h.4.clamp(-capacity, capacity)), false) }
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
                let (wm, lsum, iw2, ax) = axle_in(x);
                let kk = ax.stiffness * dt + ax.damping;
                let den = 1.0 + kk * dt * (1.0 / ig + 1.0 / iw2);
                let a = (ax.stiffness * self.axles[x].twist + kk * (wg - wm) + kk * dt * (lsum / iw2 - drag / ig)) / den;
                let b = kk * dt / (ig * den);
                let (clutch, tg, input_drag) = clutch_for(a, b);
                let shaft = a + b * tg;
                axle_torques[x] = shaft;
                (clutch, tg, input_drag, shaft)
            }
        };

        let mut out = DrivetrainOutput {
            gear: self.gear,
            engine_torque,
            indicated_power: indicated * self.omega.max(0.0),
            starter_torque,
            dog_impulse,
            limiter,
            grinding,
            cranking,
            ..Default::default()
        };
        self.gear_node_omega = wg + (tg - shaft - drag) / ig * dt;
        self.omega += (crank_torque - clutch) / ie * dt;
        self.input_omega = if in_gear { g * self.gear_node_omega } else { self.input_omega + (clutch - input_drag) / ii * dt };
        self.last_clutch_torque = clutch;
        out.clutch_slip_rpm = (self.omega - self.input_omega) / RPM_TO_RAD_S;
        if in_gear {
            out.loss_power = (clutch * g - tg) * self.gear_node_omega;
        }
        out.loss_power += drag * self.gear_node_omega + input_drag * self.input_omega;

        // Each driven axle's differential: equal split, plus a limited-slip
        // transfer that holds the side gears together through the
        // half-shafts' springs this step, up to its capacity. Per shaft:
        // stiffness k/2, damping c/2.
        for x in 0..2 {
            if !d.layout.drives(x) {
                continue;
            }
            let ax = p.axle(x);
            let state = &mut self.axles[x];
            state.input_omega = if d.layout == DriveLayout::All { axle_omegas[x] } else { self.gear_node_omega };
            let shaft = axle_torques[x];
            let (l, r) = (2 * x, 2 * x + 1);
            let (ks, cs) = (0.5 * ax.stiffness, 0.5 * ax.damping);
            let kks = ks * dt + cs;
            let wheel_inertia = wheel_inertias[l];
            let (lsd, locked) = ax.lsd.map_or((0.0, false), |lp| {
                let ramp = if shaft >= 0.0 { lp.power_ramp } else { lp.coast_ramp };
                let capacity = lp.preload + ramp * shaft.abs();
                let half_speed = 0.5 * (wheel_omegas[l] - wheel_omegas[r]);
                let half_load = 0.5 * (load_torques[l] - load_torques[r]);
                let hold = (ks * state.twist_diff + kks * (dt * half_load / wheel_inertia - half_speed))
                    / (1.0 + kks * dt / wheel_inertia);
                (hold.clamp(-capacity, capacity), hold.abs() <= capacity)
            });
            state.lsd_torque = lsd;
            state.lsd_locked = locked;
            out.lsd_torque[x] = lsd;
            out.wheel_torques[l] = 0.5 * shaft + lsd;
            out.wheel_torques[r] = 0.5 * shaft - lsd;
        }

        out.clutch_torque = clutch;
        out.shaft_torque = shaft;
        out.axle_torques = axle_torques;
        (out.centre_torque, out.centre_locked) = centre;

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
        if !self.fuel {
            self.engine = EngineState::Stalled;
        }
        out.stalled = self.engine == EngineState::Stalled;
        out.rpm = self.rpm();
        out.input_rpm = self.input_rpm();
        out
    }

    /// Advance the half-shaft twists with the wheels' speeds [FL, FR, RL,
    /// RR] after they have integrated this step (implicit: the gear node,
    /// and the centre differential's outputs, are already at their
    /// end-of-step speeds).
    pub fn integrate_twist(&mut self, wheel_omegas: [f64; 4], dt: f64) {
        apex_core::profile_scope!("drivetrain twist");
        let layout = self.params.driveline.layout;
        for x in 0..2 {
            if !layout.drives(x) {
                continue;
            }
            let (l, r) = (2 * x, 2 * x + 1);
            let ax = self.params.axle(x);
            let a = &mut self.axles[x];
            let wm = 0.5 * (wheel_omegas[l] + wheel_omegas[r]);
            a.twist += (a.input_omega - wm) * dt;
            // Differential mode: side gears held together by the LSD, or
            // the shafts carrying exactly the transfer (an open
            // differential: none, so the two shafts stay equally wound).
            let (ks, cs) = (0.5 * ax.stiffness, 0.5 * ax.damping);
            a.twist_diff = if a.lsd_locked {
                a.twist_diff - 0.5 * (wheel_omegas[l] - wheel_omegas[r]) * dt
            } else {
                (a.lsd_torque * dt + cs * a.twist_diff) / (ks * dt + cs)
            };
        }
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

    /// Two driven (rear) wheels as plain inertias with given road load
    /// torques; the load can be a linear "road" spring-damper to the wheel
    /// speed.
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

    /// Without fuel (APE-189) a running engine dies at once and stays dead:
    /// auto-start does not crank it, the starter cranks it but it never
    /// catches, and a bump start does not take. With the supply back
    /// auto-start brings it to idle.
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
        // Pushed in gear well above idle: no bump start.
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
        assert!(!rig.dt.stalled() && (rig.dt.rpm() / idle - 1.0).abs() < 0.04, "{} rpm", rig.dt.rpm());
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
        // Slipping: transfer at capacity, towards the slower (right) wheel.
        assert!((out.lsd_torque[1] + capacity).abs() < 1e-9, "{} vs {capacity}", out.lsd_torque[1]);
        assert!(out.wheel_torques[3] - out.wheel_torques[2] > 0.99 * 2.0 * capacity);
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
        assert!((out.lsd_torque[1] + 25.0).abs() < 0.1, "transfer {}", out.lsd_torque[1]);
        let [.., l, r] = rig.dt.twists();
        assert!(((l - r) * ks - 2.0 * out.lsd_torque[1]).abs() < 0.5, "twists {l} {r}: {} N m", (l - r) * ks);
    }

    #[test]
    fn open_diff_winds_both_half_shafts_alike() {
        // One wheel in the air, the other on the road: the torques and the
        // twists stay equal on both sides, whatever the wheel speeds do.
        let mut rig = Rig::new(params(), 0.6);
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
                assert!(out.lsd_torque[1] >= -1e-9, "{out:?}");
                if out.lsd_torque[1] >= lsd.preload - 1e-9 && first_slip.is_none() {
                    first_slip = Some(i as f64 * h);
                }
            }
            // Twist difference rate 0.3 rad/s: capacity after 2 * 150 / (6000 * 0.3) s.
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

    /// Four wheels as plain inertias with road load torques, any layout.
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
        let mut p = params();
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
        // Front drive from rest: the fronts turn, the rears get nothing,
        // and `[lsd]` is the front axle's.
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
        // From TOML: the layout is lowercase, and the centre's unknown
        // fields are refused.
        let car = CAR.replace("[driveline]", "[driveline]\nlayout = \"all\"") + "\n[centre_diff]\nfront_share = 0.4\npreload = 50.0\n";
        let parsed: CarParams = toml::from_str(&car).unwrap();
        assert_eq!(parsed.driveline.layout, DriveLayout::All);
        assert_eq!(parsed.centre_diff.as_ref().map(|c| (c.front_share, c.preload, c.viscous)), Some((0.4, 50.0, 0.0)));
        assert!(toml::from_str::<CarParams>(&(car + "split = 1.0\n")).is_err());
    }

    #[test]
    fn open_centre_diff_splits_torque_as_set() {
        // Road-held wheels in second gear: the front gets exactly its share
        // whatever the two axles' shafts do, even with a softer front.
        let share = 0.35;
        let centre = CentreDiffParams { front_stiffness: Some(7000.0), ..CentreDiffParams::open(share) };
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
        // Front wheels in the air: they spin up and the open centre can only
        // put on the rear what the light front axle takes, in proportion.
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
        // Light road on the front, heavy on the rear: a locked centre turns
        // both axles at one speed and moves torque to the rear (X < 0).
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
            // Steady: each axle carries its own road load.
            let [f, r] = out.axle_torques;
            assert!((r / f - 7.5).abs() < 0.05 * 7.5, "h {h}: {f} {r}");
        }
    }

    #[test]
    fn centre_clutch_winds_up_then_slips_at_its_capacity_without_chatter() {
        // Neutral, front wheels held at 30.0 rad/s and the rears at 30.3
        // (say a smaller rear tire): the clutch holds the outputs together
        // and both shafts wind up against each other, the transfer to the
        // slower (front) axle growing as k Dw / 2 from the dampers' c Dw / 2
        // (equal shafts, gear node at the mean), until it reaches the
        // preload. Then it slips there, every step, at both step sizes.
        let centre = CentreDiffParams { preload: 150.0, ..CentreDiffParams::open(0.5) };
        let p = awd(centre);
        let (k, c) = (p.driveline.stiffness, p.driveline.damping);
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
                    // Once slipping it stays at capacity: no chatter.
                    Some(_) => assert!(!out.centre_locked && (x - 150.0).abs() < 1e-9, "h {h} step {i}: {out:?}"),
                }
                last = x;
            }
            let t = first_slip.expect("never slipped");
            assert!((t / expected - 1.0).abs() < 0.05, "h {h}: slipped at {t:.4} s vs {expected:.4}");
        }
    }

    #[test]
    fn viscous_coupling_drives_the_front_by_the_speed_difference() {
        // On-demand: all to the rear (share 0) and a viscous coupling. Rear
        // wheels held 1 rad/s faster than the fronts: the coupling moves
        // viscous * 1 rad/s forward, smoothly, at either step size.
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
        // Fronts on smaller tires turn 4 % faster at the same road speed. A
        // locked centre with the front final drive matched (0.96) holds them
        // without winding up; with equal final drives it winds both axles
        // up against each other.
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
}
