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
//! # Unequal half-shafts and the differential's own inertia
//!
//! The two shafts of an axle may differ (`kl`, `cl` and `kr`, `cr`: a
//! transverse engine's long and short shaft, [`PerShaft`]), and the side
//! and spider gears may have inertia `Jd` in the differential mode (the side
//! gears turning against each other at `+-wd` about the carrier, the spiders
//! spinning on their pins). With `K = kl + kr`, `dK = kl - kr` (and `C`,
//! `dC`), the shaft torques' sum and difference are
//!
//! ```text
//!   T = Tl + Tr = K theta + C theta' + dK theta_d + dC theta_d'
//!   D = Tl - Tr = dK theta + dC theta' + K theta_d + C theta_d'
//! ```
//!
//! (`theta_d = (theta_l - theta_r) / 2`), so unequal shafts couple the
//! common and differential modes. The differential mode obeys
//! `Jd wd' = F - D`, `F` the limited-slip clutches' torque on it (`2x` the
//! transfer from right to left; 0 open); massless side gears make it
//! algebraic, `D = F`. Over a step (implicit, backward Euler) its
//! end-of-step twist rate is linear in the common mode's for a given state
//! of the clutches: free (open, or slipping with `F` at the capacity) or
//! holding the side gears to the carrier (`wd = 0`, whatever `F` that
//! takes). So `T` stays linear in the common-mode rate and the solve below
//! is unchanged; an open differential with unequal shafts is the two in
//! series (`4 kl kr / (kl + kr)` in the common mode), a held one in
//! parallel (`kl + kr`). Equal shafts and massless gears decouple the modes
//! exactly as before.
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
//! implicitly, so the whole driveline is solved in closed form each step,
//! stable at any step size and without chatter. The common mode (the shunt)
//! is taken at the step's midpoint: the step's torque is the shafts' at
//! the mean of the start and end twist rates `r_bar = (r0 + r) / 2` and at
//! the twist half a step on, `K (theta + dt r_bar / 2) + C r_bar`, and the
//! twist advances on `r_bar` (trapezoidal). The spring then keeps its
//! energy and only `C` damps the shunt, at any step size (APE-262: backward
//! Euler, the end-of-step twist and rate, damped it by `C + K dt`, 75 %
//! more than the AV-21's own `C` at 1 kHz and 200 % at 360 Hz). The
//! differential mode stays on backward Euler: with spider gears it rings
//! far above what a step resolves, which only that damps. Either way the
//! step's torques stay linear in the end-of-step rates:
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
//!    the same torque `Ts / 2` on both shafts, so the two (equal) shafts only
//!    differ in twist when something acts across the side gears. A
//!    limited-slip differential does: its clutch packs lock the side gears
//!    together (the transfer that holds them, through the shafts' springs,
//!    clamped to the locking capacity `preload + ramp |Ts|`) and the shafts
//!    wind up against each other when the wheels turn at different speeds.
//!    With unequal shafts the clutches' state changes `Ts` too: the step
//!    solves with them holding, and if the transfer that takes exceeds the
//!    capacity (at that `Ts`) solves again with them slipping, the transfer
//!    iterated until it is the capacity at the slipping solution's own
//!    `Ts` (APE-244; at the held `Ts` it was 1.6-1.9 % off), as the centre
//!    differential below does.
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
//! capacity towards the slower axle. Slipping changes `Tin`, and so the
//! capacity: `X` is iterated (secant steps, two to five solves) until it
//! is the capacity at the slipping solution's own `Tin` (APE-249; taking
//! it at the held `Tin` was up to 75 % off when the front wheels lock
//! under braking). Massless outputs have no speed to overshoot, so the
//! choice is exact each step: no chatter. Each axle's differential then
//! splits its own torque as in step 3.
//!
//! With the wheels held, the shunt rings on both axles' springs (the
//! front's referred through `front_ratio`): in parallel through a held
//! centre, in series through an open one's split
//! ([`DrivetrainParams::shunt_stiffness`]).
//!
//! Road loads and brakes act on the wheels: the solve uses the road load
//! torques from this step's contact, and the wheels' Coulomb friction (brake
//! and rolling resistance, [`Drivetrain::set_wheel_friction`]) as the
//! clamp the wheels integrate with: a wheel its friction can stop by the
//! end of the step is held at rest in the solve, otherwise it slips with
//! the friction against its speed (APE-261; before, the solve let a braked
//! axle spin up under the road's torque, and at 360 Hz a wound shaft held
//! by the brakes put none of its torque on the gear node). Each wheel has
//! its own clamp (APE-276): one held while the other turns couples the
//! differential's common and differential modes, so a limited-slip or
//! held differential's transfer, and unequal shafts', come from the speeds
//! the wheels really end the step at (the clamp was per axle, the
//! differential mode taking the wheels as free: on a split-mu stop with an
//! LSD the solve's wheel speeds were up to 2.9 rad/s off the wheels' own
//! at 360 Hz). The twists are updated afterwards from the wheels' actual
//! new speeds ([`Drivetrain::integrate_twist`]).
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
//!   R, N, 1, 2, ... with an ignition cut on upshifts and a throttle blip
//!   on downshifts, `gearbox.shift_time` in neutral. With a shift barrel
//!   (`[gearbox.barrel]`, [`BarrelParams`]) it flat shifts: the clutch
//!   stays closed, the cut or blip unloads the dogs, and the barrel pushes
//!   the new gear's dogs at their faces after `shift_time`; the clutch
//!   takes up whatever speed the engine still has to lose or gain,
//!   slipping at its capacity if it must. Without a barrel the box opens
//!   the clutch at each engagement and ramps it back in over
//!   `engage_time` (an aided mode). Down from first (to neutral) and from
//!   neutral (to reverse) only when nearly stopped. Used by the robot
//!   driver and paddles.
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
//! The exchange is a plastic impact that loses
//! `E = mu (wi - G wg)^2 / 2` (`mu = Ii Ig / (Ig + G^2 Ii)`, the two
//! inertias in series at the input shaft). Above what the dog faces can take
//! (`gearbox.dog_bounce_energy`) the dogs bounce out instead
//! (`DrivetrainOutput::dog_bounce`): they pass only the impulse of an
//! engagement at the limit, `sqrt(2 mu E_max)`, and the box is back in
//! neutral, the lever knocked out of its slot: the gear goes in again only
//! after the lever has left the slot and come back. A fast clutchless shift
//! with the revs matched to the window above stays far inside the limit.
//! The sequential box has its own limit, the barrel's
//! (`gearbox.barrel.ratchet_energy`): there a too-hard engagement ratchets
//! (`DrivetrainOutput::dog_ratchet`), the dogs skating over the faces with
//! the impulse at the limit, and the barrel's spring pushes them at the
//! next faces on the next step, the cut or blip held on, until the speeds
//! are close enough to go in: a sequential shift never ends in neutral.
//! Without a barrel the sequential shifts always go in (`dog_energy` still
//! reports what they take).
//!
//! A flat upshift's shaft torque peak is physical, set by the clutch
//! (APE-247). The cut only unloads the dogs: on its friction alone the
//! engine loses ~130 rpm in a 50 ms cut, not the ~1900 rpm down to the new
//! gear. The rest comes off through the closed clutch, slipping at its
//! capacity, so the driveline takes `max_torque G` at once. On top of
//! that comes the input side's momentum, shared with the light gear node by
//! the dogs' impact. The FF1600's 1 -> 2 peaks at ~1.45x `max_torque G eta`
//! (2446 N m against 1680). It scales with `max_torque` (1.5x capacity:
//! 3048 N m; 0.75x: 2017 N m). A longer cut barely moves it (80 ms: 2422
//! N m). A massless input side would take it to 2008 N m. Coarser steps
//! damp the ~30 Hz ring and read lower (360 Hz: 2182 N m; 1 kHz is within
//! ~6 % of the converged 4 kHz value, 2603 N m). Holding the cut until the
//! revs match would take ~0.7 s, so real flat shifts don't do it either:
//! cuts run ~60-80 ms. The aided mode without a barrel reads lower (1668
//! N m) only because it opens the clutch and ramps it back in.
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
//! engine catches and its idle governor takes it up to idle (a cold one
//! to a fast idle, see Oil temperature). With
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
//! # Compression while not firing
//!
//! With `[engine.compression]` ([`CompressionParams`]) a dead engine (being
//! cranked, coasting down, towed in gear) feels its cylinders' gas forces:
//! each cylinder of a four-stroke, firing evenly every `720 / n` degrees,
//! compresses its charge polytropically from bottom dead centre and gets
//! back all but `loss` of that pressure on the way down. The torque swings
//! twice a revolution on a four-cylinder engine, so the cranking speed
//! oscillates, slowest at each compression's top dead centre. The crank
//! angle is integrated each step (deterministic, 0 at cylinder 1's
//! compression top dead centre, over 720 degrees: [`Drivetrain::crank_angle`]),
//! and the step applies the gas torque averaged over the angle the crank
//! will sweep (the gas work over the step divided by it), so the work is
//! right at any step size. Each closed cylinder carries its charge
//! ([`Charge`], APE-273): its pressure leaks towards the air's at the
//! piston's volume past the rings and valves (time constant 0.5 s [est]),
//! so an engine stopped in gear holds its compression against the gearbox
//! for a moment only, and a leaked cylinder turned from rest compresses or
//! expands the air it holds from there. The loss past top dead centre and
//! the leak only take energy out of the gas, so a dead crank's gas forces
//! are passive: nudged at rest it stays put. (Before, the gas torque was a
//! full charge's faded by the crank's speed, `w / (w + 1 rad/s)`; pushing
//! a leaked charge's expansion along the motion it swung a free crank
//! nudged to 0.1 rpm up to ~250-320 rpm, and near top dead centre it let a
//! slowing crank through a compression it could not have passed.) A
//! cranked engine catches as a cylinder reaches top dead centre if the crank
//! turned at `starter.fire_rpm` or more on average over the firing interval
//! before it, the stroke that drew in and compressed its charge (without
//! `[engine.compression]`: as soon as the crank turns that fast). A petrol
//! engine needs ~70-120 rpm (MAHLE's starter brochure RE 1 326), so 100
//! rpm, not the slowest point of the swing at top dead centre (APE-259:
//! that kept the FF1600 from starting at 0 degC). A starter well under
//! the compression's peak (50 N m on the FF1600's ~90) is thrown back by
//! each compression and gets over only as it leaks, a mean of ~40 rpm: it
//! never catches, nor does the first compression from rest.
//!
//! # Oil temperature
//!
//! The engine's oil and coolant are one lumped temperature ([`OilParams`],
//! APE-244), warm (90 degC, the thermostat) unless set cold
//! ([`Drivetrain::set_oil_temperature`]). Cold oil is thick: the friction
//! scales with its viscosity to the power 0.25, about twice the warm
//! friction at 20 degC (Sandoval and Heywood, SAE 2003-01-0725, predict
//! about twice for a cold engine) and five times at -20 degC, so the
//! starter cranks slower (FF1600 mean 272 rpm warm, 240 at 20 degC, 108 at
//! -20 degC, chassis-rig). Both cars start down to -20 degC (time to
//! catch 0.21 s warm, 0.74 s at -20 on the FF1600) and not at -30 (mean 39
//! rpm), as passenger cars' published limits of about -18 to -25 degC.
//! Cold, the ECU fast-idles (+0.5 % of idle per kelvin below the
//! thermostat, up to +60 %) and lets its idle air valve open wider, up to
//! the friction's factor times the warm limit [est]: the FF1600 idles at
//! ~1300 rpm at 20 degC, the AV-21 at ~2400 (before, it never reached idle
//! at -10 degC).
//!
//! The engine warms on its indicated power, or its friction's work when
//! the wheels drive it, and loses heat to the air (8 W/K, a ~2 h time
//! constant) [est]: idling from 20 degC the FF1600 reaches the thermostat
//! in ~48 min, and on a lap in ~65 s; switched off warm it is at ~47 degC
//! two hours later. A running engine makes more heat than it loses there,
//! so a warm one stays exactly warm (`drive --cold-engine` starts the
//! driver's engine off at the air's temperature).
//!
//! # Firing pulses
//!
//! Once it runs, the torque curve gives the mean, and (with
//! `[engine.compression]`, unless `firing_pulses = false`) the cylinders'
//! gas forces swing about it ([`CompressionParams::firing_ripple`]): each
//! compresses its charge at the intake's pressure (from ~0.25 bar on a
//! closed throttle to `intake_pressure` wide open, 1 bar unboosted; no
//! loss net, the hot engine gets it back on the way down) and burns it from
//! the spark (`spark_advance`, 15 degrees before top dead centre by
//! default) over 45 degrees along a Wiebe curve. Each bit burnt raises the
//! pressure at the volume it burns in and then follows a polytrope with
//! the piston until the exhaust opens at bottom dead centre. The heat is
//! whatever makes the cycle's work the indicated torque (the curve plus
//! friction and pumping), so over a whole cycle the pulses add nothing and
//! the mean is exactly the curve's. The step applies the pulse averaged
//! over the angle the crank sweeps, as the compression above, so they are
//! right in energy at 360 Hz too, where a step sweeps up to half a firing
//! interval. The crank's angle advances by its mean speed over the step
//! (the trapezoid of start and end), the angle its kinetic energy takes
//! the torque over; on the end-of-step speed the pulses lost energy, ~T^2
//! dt / 2 Ie (APE-253: the AV-21 0.1 s a lap at Spa). They shake the
//! engine against the driveline at the firing frequency (twice a
//! revolution on a four: ~33 Hz at a 1000 rpm idle).
//! Peak cylinder pressure at full load ([`CompressionParams::firing_pressure`],
//! chassis-rig): FF1600 ~60 bar ~18 degrees after top dead centre; AV-21
//! ~150 bar at 2.7 bar boost with its spark retarded (185 at 15 degrees).
//!
//! The crank's speed swings with them (FF1600 ±17 rpm at idle; AV-21 ~28
//! rpm RMS at speed), so what acts on the engine speed reads its mean over
//! the last firing interval ([`Drivetrain::mean_rpm`], what an ECU counts
//! from the crank trigger): the limiter, the idle governor and the robot's
//! shift points. On the crank's own speed the swing picked the robot's
//! downshifts (APE-245: the AV-21 at Spa spent 16.3 s a lap in third
//! instead of 10.0, and laps 2 and 3 at Oulton Park drifted 0.24 s apart).
//!
//! Known simplifications: the input shaft's inertia in gear is reflected
//! without the mesh losses; no torque steer from unequal shaft angles (the
//! shafts are only torsional); the centre differential has no inertia; the
//! two wheels on an axle have equal inertia; the gas forces assume an
//! infinitely long connecting rod and valves closed from bottom dead centre
//! to bottom dead centre; combustion is the same in every cylinder and
//! every cycle, with one burn shape and spark advance at all speeds and
//! loads; the boost follows the torque curve's share of its peak rather
//! than a turbo model.

// Run every step: no Arc, Mutex, RefCell or HashMap (docs/ARCHITECTURE.md).
#![deny(clippy::disallowed_types)]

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

/// 0 degC [K].
const ZERO_CELSIUS: f64 = 273.15;

/// Most secant steps a slipping clutch's capacity takes ([`at_capacity`]).
const CAPACITY_ITERATIONS: usize = 12;

/// One four-stroke cycle of the crank [rad].
const CYCLE: f64 = 4.0 * PI;

/// Air pressure the cylinders draw in and push against [Pa]
/// (standard atmosphere).
const ATMOSPHERE: f64 = 101_325.0;

/// Polytropic exponent of the charge compressed at cranking speed [-]:
/// below air's 1.4 for the heat it loses to the cold walls.
const POLYTROPIC: f64 = 1.3;

/// Time constant of a closed cylinder's leak past the rings and valves
/// [s] [est]: its pressure relaxes towards the air's at the piston's
/// volume as `exp(-t / this)`, so a dead engine stopped in gear holds its
/// compression against the gearbox for about a second (an engine turned
/// slowly by hand bleeds its compression off in about that). At cranking
/// speed (a compression stroke in ~0.1 s) it loses ~15 %, about what
/// keeps both cars starting down to -20 degC and not at -30 as before
/// (APE-273; the old fade `w / (w + 1 rad/s)` did that by the speed).
const LEAK_TIME: f64 = 0.5;

/// Most cylinders `[engine.compression]` may have.
const MAX_CYLINDERS: usize = 16;

/// A closed cylinder's charge while the engine is not firing (APE-273): its
/// gauge pressure at volume `v` is `p0 (a (bdc / v)^n - b)`, constant `a`
/// and `b` along a stroke, so the gas force is conservative there. The air
/// drawn in at bottom dead centre is `a = b = 1`; past the compression's top
/// dead centre both scale by `1 - loss` (heat to the cold walls, blow-by);
/// and the leak past the rings and valves relaxes `a` towards `b (v /
/// bdc)^n`, the air's pressure at the volume the piston is at. Each of
/// these only takes energy out of the gas (as the opening valves do at
/// bottom dead centre), so a dead crank's gas forces are passive: a leaked
/// cylinder resists the piston either way.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Charge {
    a: f64,
    b: f64,
}

impl Charge {
    /// The air drawn in at bottom dead centre.
    const FULL: Self = Self { a: 1.0, b: 1.0 };

    fn scaled(self, k: f64) -> Self {
        Self { a: k * self.a, b: k * self.b }
    }
}

/// Each cylinder's [`Charge`].
type Charges = [Charge; MAX_CYLINDERS];

/// Crank angle the combustion takes, start to end of a Wiebe burn [rad]
/// (45 degrees) [est]: 10-90 % takes ~25 degrees, typical of a fast-burning
/// four-valve engine at load.
const BURN_ANGLE: f64 = 45.0 * PI / 180.0;

/// Wiebe burn shape: efficiency parameter `a` (99.3 % burnt at the end)
/// and form factor `m` [-], the usual spark-ignition values.
const WIEBE_A: f64 = 5.0;
const WIEBE_M: f64 = 2.0;

/// Eight-point Gauss-Legendre nodes and weights on [-1, 1] (positive half).
const GAUSS_8: [(f64, f64); 4] = [
    (0.183_434_642_495_649_8, 0.362_683_783_378_362),
    (0.525_532_409_916_329, 0.313_706_645_877_887_3),
    (0.796_666_477_413_626_7, 0.222_381_034_453_374_5),
    (0.960_289_856_497_536_3, 0.101_228_536_290_376_3),
];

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
    /// The cylinders' gas forces while the engine is not firing; absent =
    /// none (a dead engine turns against `friction` alone).
    #[serde(default)]
    pub compression: Option<CompressionParams>,
    /// The engine's oil and coolant, one lumped temperature
    /// (`[engine.oil]`, APE-244): cold oil is thick, so the friction is
    /// higher and the starter cranks slower. Absent = the defaults.
    #[serde(default)]
    pub oil: OilParams,
}

/// The engine's oil and coolant as one lumped temperature (APE-244). The
/// friction (`friction`, measured warm) scales with the oil's viscosity,
/// `(nu(T) / nu(warm))^friction_exponent`, the viscosity from a Vogel fit
/// through its 40 and 100 degC values. The engine warms on `heat_share` of
/// its indicated power, or on its friction's work when that is more (the
/// wheels driving it on a closed throttle), into `heat_capacity`, and
/// loses `cooling` per kelvin above the air (APE-259); the thermostat holds
/// it at `warm`. A running engine makes more heat than it loses there (the
/// FF1600 idling: ~1.3 kW against ~0.6 kW), so it stays exactly warm; a
/// stopped one cools towards the air. Cold, the ECU raises the idle speed
/// (`fast_idle`) and opens the idle air valve wider against the thicker
/// oil.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct OilParams {
    /// Running temperature, where the thermostat holds it [K] (default
    /// 90 degC) [est].
    pub warm: f64,
    /// The oil's kinematic viscosity at 40 and 100 degC [mm^2/s] (default
    /// 95 / 14, a typical 10W-40's datasheet values) [est].
    pub viscosity: [f64; 2],
    /// Friction per viscosity, `(nu / nu_warm)^n` [-] (default 0.25: about
    /// twice the warm friction at 20 degC, as Sandoval and Heywood's model
    /// predicts for a cold engine, SAE 2003-01-0725) [est].
    pub friction_exponent: f64,
    /// Heat capacity of the oil, coolant and the block they warm [J/K]
    /// (default 60 kJ/K: ~4 l of oil, ~5 l of coolant, ~60 kg of iron) [est].
    pub heat_capacity: f64,
    /// Share of the indicated power that heats them [-] (default 1: the
    /// coolant and oil take about as much heat as the indicated work at
    /// part load) [est].
    pub heat_share: f64,
    /// Heat lost to the air per kelvin above it [W/K] (default 8: a
    /// stopped engine's ~2 h time constant with the default heat
    /// capacity, ~50 degC two hours after a hot stop in 20 degC air)
    /// [est]. Still air: the car's speed does not change it.
    pub cooling: f64,
    /// Cold fast idle: the idle governor's target rises by this share of
    /// `idle_rpm` per kelvin below `warm`, up to +60 % (default 0.005: +35 %
    /// at 20 degC, +50 % at -10 degC; road ECUs fast-idle a cold engine at
    /// ~1200-1500 rpm against ~800 warm) [est].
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
    /// Kinematic viscosity at `temperature` [K] [mm^2/s]: Vogel,
    /// `nu = a exp(b / (T + c))`, `c` 95 K above -273.15 degC (typical of
    /// mineral and semi-synthetic oils), through the two datasheet values.
    pub fn viscosity(&self, temperature: f64) -> f64 {
        let [v40, v100] = self.viscosity;
        let c = 95.0;
        let b = (v40 / v100).ln() / (1.0 / (40.0 + c) - 1.0 / (100.0 + c));
        v100 * (b * (1.0 / (temperature - ZERO_CELSIUS + c) - 1.0 / (100.0 + c))).exp()
    }

    /// The engine's friction at `temperature` [K] over its warm friction.
    pub fn friction_factor(&self, temperature: f64) -> f64 {
        if temperature >= self.warm {
            return 1.0;
        }
        (self.viscosity(temperature) / self.viscosity(self.warm)).powf(self.friction_exponent)
    }

    /// The idle governor's target at `temperature` [K] over the warm
    /// `idle_rpm`: 1 warm, up to 1.6 cold (the fast idle).
    pub fn idle_factor(&self, temperature: f64) -> f64 {
        if temperature >= self.warm {
            return 1.0;
        }
        1.0 + (self.fast_idle * (self.warm - temperature)).min(0.6)
    }
}

/// The cylinders of a four-stroke engine compressing their charge while it
/// is not firing (`[engine.compression]`): see the module docs.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CompressionParams {
    /// Number of cylinders, firing evenly every 720 / n degrees.
    pub cylinders: u32,
    /// Swept volume of all the cylinders together [m^3].
    pub displacement: f64,
    /// Geometric compression ratio [-].
    pub ratio: f64,
    /// Share of the compression's pressure above the air's that the
    /// expansion stroke no longer has at cranking speed (heat lost to the
    /// cold walls, blow-by past the rings) [-]: the work a compression
    /// costs net, `loss` times what it took.
    pub loss: f64,
    /// Firing pulses while the engine runs (default on, APE-245): each cylinder's
    /// combustion pressure on its expansion stroke, and its compression at
    /// the intake's pressure, about the torque curve's mean (see the module
    /// docs). Off: a running engine gives its mean torque only.
    #[serde(default = "pulses_on")]
    pub firing_pulses: bool,
    /// Intake manifold pressure at full throttle and the torque curve's
    /// peak [bar absolute] (default 1: unboosted). A turbo's boost: the
    /// intake follows the curve's torque share from 1 bar up to it, so it
    /// is lower off boost (the curve's turbo lag is in the curve).
    #[serde(default = "unboosted")]
    pub intake_pressure: f64,
    /// Spark advance at full load [deg before top dead centre] (default
    /// 15: about the best timing, half the charge burnt ~8 degrees after
    /// top dead centre). A boosted engine knock-limited at full load runs
    /// it later. It moves the combustion's pressure, not the torque (the
    /// torque curve has it).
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
    /// Combustion's start, at the spark, past firing top dead centre [rad].
    fn burn_start(&self) -> f64 {
        -self.spark_advance.to_radians()
    }

    /// One cylinder: swept and clearance volume [m^3].
    fn volumes(&self) -> (f64, f64) {
        let swept = self.displacement / f64::from(self.cylinders);
        (swept, swept / (self.ratio - 1.0))
    }

    /// Work the gas of one cylinder has done on the crank from bottom dead
    /// centre at the start of its compression stroke to angle `phi` past
    /// that stroke's top dead centre (`-pi` = that bottom dead centre;
    /// `phi` in [-2 pi, 2 pi)) [J]. Negative while compressing, most of it
    /// back on the way down; from the next bottom dead centre on, the net
    /// [`Self::cycle_work`] (`loss` times what the compression took).
    fn cylinder_work(&self, phi: f64) -> f64 {
        self.cylinder_work_losing(phi, self.loss)
    }

    /// [`Self::cylinder_work`] with the expansion losing `loss` of the
    /// compression's pressure (0: a hot engine turning fast, whose
    /// compression costs nothing net).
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

    /// `(bdc / v)^n`: a full charge's pressure at volume `v` [m^3] over
    /// the air's [-].
    fn compressed(&self, v: f64) -> f64 {
        (self.volume(PI) / v).powf(POLYTROPIC)
    }

    /// Gas work on the crank of a closed cylinder holding `charge` as its
    /// volume goes from `from` to `to` [m^3] [J]: the integral of its gauge
    /// pressure `p0 (a (bdc / v)^n - b)` over the volume.
    fn closed_work(&self, charge: Charge, from: f64, to: f64) -> f64 {
        let bdc = self.volume(PI);
        let n = POLYTROPIC;
        ATMOSPHERE * (charge.a * bdc.powf(n) * (to.powf(1.0 - n) - from.powf(1.0 - n)) / (1.0 - n) - charge.b * (to - from))
    }

    /// Cylinder `i`'s angle past its compression top dead centre at crank
    /// angle `angle`, in [-2 pi, 2 pi) [rad].
    fn phase(&self, i: usize, angle: f64) -> f64 {
        (angle - i as f64 * CYCLE / f64::from(self.cylinders) + 0.5 * CYCLE).rem_euclid(CYCLE) - 0.5 * CYCLE
    }

    /// The cylinders' charges at crank angle `angle` for a crank turning
    /// too fast to leak: full on the compression stroke, `1 - loss` of it
    /// past top dead centre. (Open cylinders: full, unused.)
    fn fresh_charges(&self, angle: f64) -> Charges {
        let mut charges = [Charge::FULL; MAX_CYLINDERS];
        for (i, c) in charges.iter_mut().enumerate().take(self.cylinders as usize) {
            if (0.0..PI).contains(&self.phase(i, angle)) {
                *c = Charge::FULL.scaled(1.0 - self.loss);
            }
        }
        charges
    }

    /// The cylinders' charges at crank angle `angle` leaked down to the
    /// air's pressure: an engine stood still. Turned from there, a closed
    /// cylinder compresses or expands its air from the volume it stood at.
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

    /// The cylinders' gas work on the crank as it turns from `angle` by
    /// `sweep` [rad] [J], each closed one at its charge, and the charges
    /// after it: past a compression top dead centre (either way) `loss` of
    /// its pressure lost; through a bottom dead centre the valves open or
    /// close, a closed cylinder starting with a full charge there (at the
    /// air's pressure, none of its energy).
    fn sweep_charges(&self, angle: f64, sweep: f64, charges: &mut Charges) -> f64 {
        let forward = sweep >= 0.0;
        let mut work = 0.0;
        for (i, charge) in charges.iter_mut().enumerate().take(self.cylinders as usize) {
            let mut phi = self.phase(i, angle);
            let end = phi + sweep;
            let mut c = *charge;
            // The stroke the crank is in, [k pi, (k + 1) pi]: 0 expansion,
            // 1 exhaust, 2 intake, 3 compression (mod 4).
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

    /// The charges' leak over `dt` [s] at crank angle `angle`: each closed
    /// cylinder's pressure relaxes towards the air's at its volume with
    /// [`LEAK_TIME`], never past it, so the leak only ever takes energy
    /// out.
    fn leak(&self, angle: f64, dt: f64, charges: &mut Charges) {
        let keep = (-dt / LEAK_TIME).exp();
        for (i, c) in charges.iter_mut().enumerate().take(self.cylinders as usize) {
            let phi = self.phase(i, angle);
            if phi.abs() < PI {
                let air = c.b / self.compressed(self.volume(phi));
                c.a = air + (c.a - air) * keep;
            }
        }
    }

    /// A dead engine's gas torque while the crank turns from `angle` by
    /// `sweep` [rad], the cylinders holding `charges` [N m]: the work over
    /// the sweep divided by it (at no sweep, the torque at `angle`).
    fn gas_torque(&self, angle: f64, sweep: f64, charges: &Charges) -> f64 {
        if sweep.abs() < 1e-9 {
            let (swept, _) = self.volumes();
            return (0..self.cylinders as usize)
                .map(|i| {
                    let phi = self.phase(i, angle);
                    if phi.abs() >= PI {
                        return 0.0; // exhaust or intake stroke: open to the air
                    }
                    let c = charges[i];
                    ATMOSPHERE * (c.a * self.compressed(self.volume(phi)) - c.b) * 0.5 * swept * phi.sin()
                })
                .sum();
        }
        let mut after = *charges;
        self.sweep_charges(angle, sweep, &mut after) / sweep
    }

    /// One cylinder's volume `phi` past its top dead centre [m^3].
    fn volume(&self, phi: f64) -> f64 {
        let (swept, clearance) = self.volumes();
        clearance + 0.5 * swept * (1.0 - phi.cos())
    }

    /// Share of the charge burnt by `phi` past firing top dead centre
    /// [-]: a Wiebe function from the spark ([`Self::spark_advance`]) over
    /// [`BURN_ANGLE`],
    /// normalised to burn it all.
    fn burnt(&self, phi: f64) -> f64 {
        let s = ((phi - self.burn_start()) / BURN_ANGLE).clamp(0.0, 1.0);
        (1.0 - (-WIEBE_A * s.powf(WIEBE_M + 1.0)).exp()) / (1.0 - (-WIEBE_A).exp())
    }

    /// The burn rate `d burnt / d phi` [1/rad].
    fn burn_rate(&self, phi: f64) -> f64 {
        let s = (phi - self.burn_start()) / BURN_ANGLE;
        if !(0.0..=1.0).contains(&s) {
            return 0.0;
        }
        WIEBE_A * (WIEBE_M + 1.0) * s.powf(WIEBE_M) * (-WIEBE_A * s.powf(WIEBE_M + 1.0)).exp() / BURN_ANGLE / (1.0 - (-WIEBE_A).exp())
    }

    /// `∫ burn_rate(theta) v(theta)^(n - 1) d theta` from the burn's start
    /// to `phi` (no further than its end) [m^(3 (n - 1))]: each bit of
    /// charge burnt at volume `v` raises the pressure by `(n - 1) dQ / v`,
    /// which then follows the polytrope `p v^n` as the piston moves, so the
    /// combustion's pressure at `phi` is `Q K(phi) / v(phi)^n` per unit of
    /// heat `Q` (the `n - 1` folded into it). Two eight-point Gauss panels.
    fn burn_integral(&self, phi: f64) -> f64 {
        let start = self.burn_start();
        let end = phi.min(start + BURN_ANGLE);
        if end <= start {
            return 0.0;
        }
        let half = 0.5 * (end - start);
        let f = |theta: f64| self.burn_rate(theta) * self.volume(theta).powf(POLYTROPIC - 1.0);
        [start, start + half]
            .iter()
            .map(|&from| {
                let (mid, r) = (from + 0.5 * half, 0.5 * half);
                GAUSS_8.iter().map(|&(x, w)| w * (f(mid - r * x) + f(mid + r * x))).sum::<f64>() * r
            })
            .sum()
    }

    /// Work one cylinder's combustion does on the crank from the spark to
    /// `phi` past firing top dead centre (`phi` in [-2 pi, 2 pi)), per unit
    /// of heat (see [`Self::burn_integral`]) [J per unit]: the charge burns
    /// over [`BURN_ANGLE`], each bit of it then expanding along the
    /// polytrope until the exhaust opens at bottom dead centre. A bit burnt
    /// at `v0` does `(1 - (v0 / v)^(n - 1)) / (n - 1)` by volume `v`, so the
    /// sum is `(burnt - K v^(1 - n)) / (n - 1)`.
    fn burn_work(&self, phi: f64) -> f64 {
        if phi <= self.burn_start() {
            return 0.0;
        }
        let phi = phi.min(PI);
        (self.burnt(phi) - self.burn_integral(phi) * self.volume(phi).powf(1.0 - POLYTROPIC)) / (POLYTROPIC - 1.0)
    }

    /// Heat scale (see [`Self::burn_integral`]) that makes each cylinder's
    /// combustion give its share of `indicated` [N m] over a cycle.
    fn heat_for(&self, indicated: f64) -> f64 {
        indicated * CYCLE / f64::from(self.cylinders) / self.burn_work(PI)
    }

    /// The sum over the cylinders of `cylinder` (work from a cylinder's
    /// compression bottom dead centre up to an angle past its top dead
    /// centre, `per_cycle` net over its cycle) up to crank angle `angle`,
    /// unwrapped from an arbitrary datum [J].
    fn unwrapped(&self, angle: f64, per_cycle: f64, cylinder: impl Fn(f64) -> f64) -> f64 {
        let n = f64::from(self.cylinders);
        (0..self.cylinders)
            .map(|i| {
                // Angle past this cylinder's compression TDC, as whole
                // cycles and a remainder in [-2 pi, 2 pi).
                let phi = angle - f64::from(i) * CYCLE / n + 0.5 * CYCLE;
                let cycles = (phi / CYCLE).floor();
                cycles * per_cycle + cylinder(phi - cycles * CYCLE - 0.5 * CYCLE)
            })
            .sum()
    }

    /// A running engine's gas torque about its mean, averaged over the
    /// crank turning from `angle` by `sweep` [rad] [N m]: the cylinders
    /// compress their charge at `intake` [Pa] (no loss net: the hot engine
    /// gets it back) and fire, the combustion's heat scaled so that over a
    /// cycle it gives `indicated` [N m] on the crank (the torque curve's,
    /// friction and pumping added back). Zero over a whole cycle.
    pub fn firing_ripple(&self, angle: f64, sweep: f64, indicated: f64, intake: f64) -> f64 {
        if sweep.abs() < 1e-9 {
            return 0.0;
        }
        let full = self.burn_work(PI);
        let heat = self.heat_for(indicated);
        let work = |a: f64| {
            let motoring = self.unwrapped(a, 0.0, |phi| self.cylinder_work_losing(phi, 0.0)) * intake / ATMOSPHERE;
            motoring + heat * self.unwrapped(a, full, |phi| self.burn_work(phi))
        };
        (work(angle + sweep) - work(angle)) / sweep - indicated
    }

    /// A running cylinder's pressure `phi` past its firing top dead centre
    /// (`phi` in [-pi, pi], compression and expansion strokes) for
    /// `indicated` torque [N m] and `intake` [Pa] [Pa absolute]: the
    /// charge compressed from `intake` along the polytrope, and the
    /// combustion's rise on top (see [`Self::firing_ripple`]).
    pub fn cylinder_pressure(&self, phi: f64, indicated: f64, intake: f64) -> f64 {
        let (swept, clearance) = self.volumes();
        let v = self.volume(phi);
        let motoring = intake * ((swept + clearance) / v).powf(POLYTROPIC);
        motoring + self.heat_for(indicated) * self.burn_integral(phi) / v.powf(POLYTROPIC)
    }

    /// Peak cylinder pressure for `indicated` torque [N m] at `intake`
    /// [Pa] [Pa absolute], and the angle past top dead centre where it
    /// peaks [rad] (searched over the burn in 0.25 degree steps).
    pub fn firing_pressure(&self, indicated: f64, intake: f64) -> (f64, f64) {
        let step = 0.25 * PI / 180.0;
        (0..=((BURN_ANGLE + 20.0 * PI / 180.0) / step) as usize)
            .map(|k| self.burn_start() + k as f64 * step)
            .map(|phi| (self.cylinder_pressure(phi, indicated, intake), phi))
            .fold((0.0, 0.0), |best, p| if p.0 > best.0 { p } else { best })
    }

    /// Intake pressure [Pa] at `throttle` [0, 1], with `share` the torque
    /// curve's at this speed over its peak [0, 1]: ~0.25 bar closed, up to
    /// [`Self::intake_pressure`] (scaled by the share above 1 bar: the
    /// boost builds with the torque) wide open.
    pub fn intake(&self, throttle: f64, share: f64) -> f64 {
        let full = ATMOSPHERE + (self.intake_pressure * 1e5 - ATMOSPHERE).max(0.0) * share.clamp(0.0, 1.0);
        let closed = 0.25 * ATMOSPHERE;
        closed + throttle.clamp(0.0, 1.0) * (full - closed)
    }

    /// Work a compression costs net over a cycle [J] (negative).
    pub fn cycle_work(&self) -> f64 {
        self.cylinder_work(PI)
    }

    /// Gas work of all the cylinders on the crank up to crank angle
    /// `angle` (unwrapped: any angle, each cycle of each cylinder adding
    /// its net [`Self::cycle_work`]), from an arbitrary datum [J].
    #[cfg(test)]
    fn work(&self, angle: f64) -> f64 {
        self.unwrapped(angle, self.cycle_work(), |phi| self.cylinder_work(phi))
    }

    /// Gas torque on the crank at `angle` [N m] (positive driving it
    /// forward), the cylinders charged with no leak (turning fast): `d work
    /// / d angle`.
    pub fn torque(&self, angle: f64) -> f64 {
        self.gas_torque(angle, 0.0, &self.fresh_charges(angle))
    }

    /// Peak pressure at top dead centre [Pa absolute]: what a compression
    /// test reads, near enough, at cranking speed.
    pub fn peak_pressure(&self) -> f64 {
        ATMOSPHERE * self.ratio.powf(POLYTROPIC)
    }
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
    /// The slowest cranking speed a cranked engine catches at [rpm]: with
    /// `[engine.compression]`, its mean over the firing interval that ends
    /// at a cylinder's compression top dead centre (the speed the charge
    /// was drawn in and compressed at, not the slowest point of the swing,
    /// APE-259); without, the crank's speed. A petrol engine needs ~70-120
    /// rpm (MAHLE, "Starters & Alternators: Design and Function", RE 1 326),
    /// ~100 rpm as the usual rule.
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
    /// Clutch re-engagement ramp after a sequential shift without a barrel
    /// (and an H-pattern engagement without a clutch pedal); with one, the
    /// least time from a sequential engagement to the next request [s].
    pub engage_time: f64,
    /// Clutch driven plate, input shaft and the gears it turns, at the input
    /// shaft [kg m^2]. Free of the engine when the clutch is pressed, free of
    /// the wheels in neutral.
    pub input_inertia: f64,
    /// Spin losses of the free input shaft (neutral): a + b * |omega|
    /// [N m, N m s/rad]. In gear they are part of `driveline.drag`.
    pub input_drag: [f64; 2],
    /// Most energy the dogs' faces can absorb going in [J]: an engagement
    /// whose speed mismatch would lose more bounces out to neutral (see
    /// the module docs). Absent = they always go in.
    #[serde(default)]
    pub dog_bounce_energy: Option<f64>,
    /// The sequential mode's shift barrel (`[gearbox.barrel]`): flat
    /// shifts with the clutch closed. Absent = the aided sequential mode
    /// opens the clutch at each engagement and ramps it back in over
    /// `engage_time` (see the module docs).
    #[serde(default)]
    pub barrel: Option<BarrelParams>,
}

/// A sequential gearbox's shift barrel (`[gearbox.barrel]`), flat shifting:
/// the ignition cut (upshifts) or blip (downshifts) unloads the dogs, the
/// barrel pulls the old gear out and pushes the new one's dogs against
/// their faces after `gearbox.shift_time`, all with the clutch closed.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BarrelParams {
    /// Most energy a barrel engagement may lose in its impact [J]: above
    /// it the dogs ratchet over each other's faces (passing the impulse of
    /// an impact at the limit) and the barrel's spring pushes them at the
    /// next ones, the cut or blip held on, until they go in.
    pub ratchet_energy: f64,
    /// Most time a downshift's barrel waits past `gearbox.shift_time` for
    /// the blip to bring the engine up to the lower gear's speed [s]
    /// (default 0.1): it turns once the revs are within ~300 rpm of it.
    #[serde(default = "default_blip_wait")]
    pub blip_wait: f64,
}

fn default_blip_wait() -> f64 {
    0.1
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

/// A driven axle's two half-shafts' torsional stiffness or damping: both
/// together (`stiffness = 12000.0`: equal halves, or split by the shafts'
/// lengths and diameters), or each (`stiffness = [7400.0, 4600.0]`, left
/// and right).
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(untagged)]
pub enum PerShaft {
    Both(f64),
    Each([f64; 2]),
}

impl PerShaft {
    /// Both shafts together: the sum of the two.
    pub fn total(self) -> f64 {
        match self {
            Self::Both(v) => v,
            Self::Each([l, r]) => l + r,
        }
    }

    /// Each shaft's, [left, right], `Both` split in the shares `share`.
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

/// Each half-shaft's share of an axle's stiffness given for both
/// together, [left, right]: as `d^4 / L` (a solid or a uniformly hollow
/// bar), equal halves without `lengths`.
fn shaft_share(lengths: Option<[f64; 2]>, diameters: Option<[f64; 2]>) -> [f64; 2] {
    let Some(l) = lengths else {
        return [0.5; 2];
    };
    let d = diameters.unwrap_or([1.0; 2]);
    let w = [d[0].powi(4) / l[0], d[1].powi(4) / l[1]];
    [w[0] / (w[0] + w[1]), w[1] / (w[0] + w[1])]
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
    /// Torsional stiffness of the driven axle's two half-shafts, with their
    /// joints and the gearbox shafts' compliance [N m/rad]: both together
    /// (each shaft half, or as `shaft_lengths` split it), or `[left,
    /// right]`. All-wheel drive: the rear axle's, propshaft included (the
    /// front's is in `[centre_diff]`).
    pub stiffness: PerShaft,
    /// Torsional damping of the same half-shafts [N m s/rad]: both
    /// together (split as the stiffness is) or `[left, right]`.
    pub damping: PerShaft,
    /// Unequal half-shafts: each shaft's length [m], left and right. With
    /// `stiffness` (and `damping`) for both together, each shaft gets a
    /// share as `diameter^4 / length`; absent = equal halves.
    #[serde(default)]
    pub shaft_lengths: Option<[f64; 2]>,
    /// Each shaft's diameter [m], left and right, with `shaft_lengths`;
    /// absent = equal.
    #[serde(default)]
    pub shaft_diameters: Option<[f64; 2]>,
    /// Side and spider gears turning against each other [kg m^2]: the
    /// kinetic energy `Jd wd^2 / 2` when each side gear turns at `+-wd`
    /// about the carrier (`2 I_side + n I_spider (z_side / z_spider)^2`).
    /// Their turning with the carrier is in `inertia`. Absent = 0.
    #[serde(default)]
    pub spider_inertia: f64,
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
    /// front wheels: propshaft and both front half-shafts together, or each
    /// half-shaft `[left, right]` with its share of the propshaft
    /// [N m/rad, N m s/rad]; absent = as `[driveline]`'s.
    #[serde(default)]
    pub front_stiffness: Option<PerShaft>,
    #[serde(default)]
    pub front_damping: Option<PerShaft>,
    /// The front half-shafts' lengths and diameters [m], left and right, as
    /// `[driveline]`'s `shaft_lengths` and `shaft_diameters`; absent = equal.
    #[serde(default)]
    pub front_shaft_lengths: Option<[f64; 2]>,
    #[serde(default)]
    pub front_shaft_diameters: Option<[f64; 2]>,
    /// The front differential's side and spider gears, as `[driveline]`'s
    /// `spider_inertia` [kg m^2]; absent = 0.
    #[serde(default)]
    pub front_spider_inertia: f64,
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
            front_shaft_lengths: None,
            front_shaft_diameters: None,
            front_spider_inertia: 0.0,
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
    /// Each half-shaft, [left, right] [N m/rad, N m s/rad].
    stiffness: [f64; 2],
    damping: [f64; 2],
    /// Side and spider gears in the differential mode [kg m^2].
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
        // Damping for both together goes with the stiffness.
        let c = match (damping, stiffness) {
            (PerShaft::Both(c), PerShaft::Each(_)) => {
                let sum = k[0] + k[1];
                k.map(|ki| c * ki / sum)
            }
            _ => damping.each(share),
        };
        Self { stiffness: k, damping: c, spider_inertia, lsd }
    }

    /// Both shafts' stiffness in the common mode with the side gears free
    /// (an open differential: the two in series through it, `4 kl kr /
    /// (kl + kr)`; `kl + kr` for equal shafts) [N m/rad].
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
        // Shaft lengths split a stiffness for both together; positive sizes.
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
            (
                compression_ok,
                "engine.compression needs 1-16 cylinders, displacement > 0, ratio > 1, loss in [0, 1), intake_pressure 1-5 bar and spark_advance -20..60 deg",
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

    /// Each half-shaft's torsional stiffness, [FL, FR, RL, RR] [N m/rad]
    /// (as the axles' tables give them, whether driven or not).
    pub fn shaft_stiffness(&self) -> [f64; 4] {
        std::array::from_fn(|i| self.axle(i / 2).stiffness[i % 2])
    }

    /// The driven axle's (all-wheel drive: the rear's) half-shafts in the
    /// common mode through an open differential [N m/rad]: both together
    /// for equal shafts, the two in series for unequal ones. What the shunt
    /// rings on.
    pub fn common_stiffness(&self) -> f64 {
        self.axle(usize::from(self.driveline.layout != DriveLayout::Front)).common_stiffness()
    }

    /// The driveline's spring at the gear node with the wheels held [N m/rad]:
    /// what the shunt rings on. One driven axle: its half-shafts in the
    /// common mode ([`Self::common_stiffness`]). All-wheel drive: each
    /// axle's (the front's with its propshaft, `front_stiffness`, referred
    /// to the centre through `front_ratio`, `k / rho^2`); in parallel while
    /// the centre's clutch holds (or it is solid), else in series through
    /// the open differential's split, `1 / (s^2 / kf + (1 - s)^2 / kr)`.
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
    /// Crank speed at the end of the step [rpm]: it swings with the firing
    /// pulses.
    pub rpm: f64,
    /// Crank speed averaged over the last firing interval [rpm], as an
    /// ECU counts it from the crank trigger: without the firing pulses'
    /// ripple. The limiter and idle governor go by it, and so should
    /// anything that acts on the engine speed (shift points, shift
    /// lights); `rpm` without `[engine.compression]`.
    pub mean_rpm: f64,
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
    /// The cylinders' gas torque on the crank while not firing (step mean)
    /// [N m]; 0 without `[engine.compression]` or while running.
    pub compression_torque: f64,
    /// A running engine's firing pulses: its gas torque about the mean
    /// (`engine_torque`), step mean [N m]; 0 without `[engine.compression]`
    /// (or its `firing_pulses` off) or while dead.
    pub firing_torque: f64,
    /// Crank angle at the end of the step [rad, 0..4 pi]: 0 at cylinder
    /// 1's compression top dead centre.
    pub crank_angle: f64,
    pub clutch_torque: f64,
    /// Engine speed minus gearbox input speed [rpm]; 0 when locked.
    pub clutch_slip_rpm: f64,
    /// Gearbox input shaft speed [rpm].
    pub input_rpm: f64,
    /// Angular impulse the dogs put into the gear node when a gear went in
    /// (or bounced out) this step [N m s at the carrier]: positive when the
    /// input shaft was faster than the new gear wanted. 0 on other steps.
    pub dog_impulse: f64,
    /// Energy the dogs' impact lost going in this step, or would have lost
    /// when they bounced out [J] (`gearbox.dog_bounce_energy` is the limit).
    /// 0 on other steps.
    pub dog_energy: f64,
    /// H-pattern: the dogs hit too hard to go in this step and bounced out
    /// to neutral (a clunk; see the module docs).
    pub dog_bounce: bool,
    /// Sequential through a barrel: the dogs hit too hard to go in this
    /// step and ratcheted over the faces; the barrel tries again next step.
    pub dog_ratchet: bool,
    /// H-pattern: the lever is still in the slot whose dogs bounced out,
    /// the box in neutral until the lever leaves the slot and comes back.
    pub knocked_out: bool,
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
    /// Each driven wheel's spin at the end of the step as the driveline's
    /// solve predicted it [rad/s], 0 for the wheels that are not driven:
    /// with `wheel_torques`, its road load and its friction (see
    /// [`Drivetrain::set_wheel_friction`]), what the wheels' own integration
    /// gives (APE-276).
    pub predicted_wheel_omegas: [f64; 4],
    /// Torque each axle's limited-slip differential moves from right to
    /// left [N m], front and rear.
    pub lsd_torque: [f64; 2],
    /// Each axle's spider (differential-mode) speed at the end of the
    /// step: the left side gear's speed about the carrier [rad/s], front
    /// and rear (the right's is the opposite); 0 for an axle not driven.
    pub spider_omega: [f64; 2],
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
    /// Spider (differential-mode) speed: the left side gear's about the
    /// carrier [rad/s]. State with `spider_inertia` (the step leaves it at
    /// its end-of-step value), else what the step's twists imply.
    spider_omega: f64,
    /// Speed of what drives this axle's shafts at the end of the step
    /// [rad/s, at the carrier]: the gear node, or with all-wheel drive the
    /// centre differential's output; for the common-mode twist.
    input_omega: f64,
    /// Common-mode twist rate at the start of the last step and at its end
    /// [rad/s]: the twist advances on the step's mean rate.
    start_rate: f64,
    rate: f64,
}

/// The drivetrain's state: engine, gearbox, shafts and differentials as
/// they move, plain fixed-size data (APE-392). Its parameters
/// ([`DrivetrainParams`]) are the car's, borrowed by each call that needs
/// them.
#[derive(Debug, Clone, Copy)]
pub struct Drivetrain {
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
    /// The last engagement ramps the clutch back in over `engage_time`
    /// (the aided modes); false after a flat shift through the barrel.
    clutch_ramp: bool,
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
    /// Crank angle [rad, 0..4 pi], 0 at cylinder 1's compression TDC.
    crank_angle: f64,
    /// H-pattern: the slot whose dogs bounced out, until the lever leaves it.
    bounced_slot: Option<i32>,
    /// Impulse [N m s at the carrier] and energy [J] of the last dog
    /// engagement or bounce, held until the next, and how many bounces so
    /// far: for telemetry logged slower than the step.
    last_dog: (f64, f64),
    dog_bounces: u32,
    /// How many times a barrel engagement's dogs have ratcheted so far.
    dog_ratchets: u32,
    /// The angle the crank swept and the time it took, for the last steps:
    /// the ECU's mean speed over a firing interval.
    sweeps: Sweeps,
    /// Oil and coolant temperature [K] (see [`OilParams`]).
    oil_temperature: f64,
    /// The air the engine loses its heat to [K].
    ambient: f64,
    /// Time since the last cylinder's compression top dead centre [s], for
    /// the cranking speed over a firing interval.
    since_tdc: f64,
    /// Coulomb friction on each wheel's spin this step [N m], [FL, FR, RL,
    /// RR]: what the wheels clamp with (see [`Self::set_wheel_friction`]).
    wheel_friction: [f64; 4],
    /// The charge trapped in each cylinder (with `[engine.compression]`):
    /// fresh while the engine fires, leaking once it is dead (APE-273).
    charges: Charges,
}

/// How a driven axle's wheels end the step under their Coulomb friction
/// (brakes and rolling resistance), as the wheels will integrate it
/// ([`crate::Wheel::integrate_spin`]).
#[derive(Debug, Clone, Copy, PartialEq)]
enum WheelHold {
    /// Turning with nothing against their spin but the road.
    Free,
    /// Held at rest: their speed at the end of the step is zero whatever
    /// the shaft's torque (the friction can take it).
    Held,
    /// Slipping against the friction, which acts against the sign given.
    Slipping(f64),
}

/// The crank's last steps: angle swept [rad] and time [s] of each, newest
/// last in a ring, to average its speed over a firing interval.
#[derive(Debug, Clone, Copy)]
struct Sweeps {
    steps: [(f64, f64); SWEEPS],
    /// Index of the next slot to write.
    next: usize,
    len: usize,
}

/// Steps kept: a firing interval of a four at 1 kHz down to ~470 rpm.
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

    /// Mean speed over the last `interval` [rad] of crank angle [rad/s]
    /// (over what there is, if the steps kept cover less), or None with
    /// nothing kept. The firing pulses swing the speed periodically in the
    /// angle, so over one firing interval their ripple averages out.
    fn mean(&self, interval: f64) -> Option<f64> {
        let (mut angle, mut time) = (0.0f64, 0.0f64);
        for k in 0..self.len {
            let (a, t) = self.steps[(self.next + SWEEPS - 1 - k) % SWEEPS];
            if angle.abs() + a.abs() >= interval && a.abs() > 0.0 {
                // Part of this step, to land on the interval exactly.
                let share = (interval - angle.abs()) / a.abs();
                return Some((angle + share * a) / (time + share * t));
            }
            angle += a;
            time += t;
        }
        (time > 0.0).then(|| angle / time)
    }
}

/// What the dogs did when a gear was selected.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Engagement {
    /// Angular impulse into the gear node [N m s at the carrier].
    impulse: f64,
    /// Energy the dogs' impact would lose going in [J].
    energy: f64,
    /// Bounced out to neutral instead of going in.
    bounced: bool,
}

/// State of a differential's clutches (or a spool's) over a step.
#[derive(Debug, Clone, Copy, PartialEq)]
enum DiffClutch {
    /// Free: open, or slipping with this torque on the differential mode
    /// [N m], twice the transfer from right to left.
    Free(f64),
    /// Holding the side gears to the carrier.
    Held,
}

/// One driven axle's differential mode over a step, from its state at the
/// start: the step's shaft torque difference `D` and common-mode shaft
/// torque `T` in terms of the common-mode twist rate at the end of the
/// step, `r` (see the module docs: `K`, `dK`, ...). The common mode is
/// taken at the step's midpoint (`r_bar = (r0 + r) / 2`, `theta_bar =
/// theta + dt r_bar / 2`), the differential mode at its end
/// (`theta_d + dt r_d`, `r_d`):
///
/// ```text
///   T = K theta_bar + C r_bar + dK (theta_d + dt r_d) + dC r_d
///   D = dK theta_bar + dC r_bar + K (theta_d + dt r_d) + C r_d
/// ```
///
/// Each wheel ends the step at `w' = a + b T_wheel` ([`WheelEnd`], its
/// friction's clamp in it), its shaft's torque `T_wheel = (T +- D) / 2`;
/// so their mean and half difference are
///
/// ```text
///   wm' = a_bar + c_d T + c_t D,   hs' = a_half + c_t T + c_d D
/// ```
///
/// with `c_d = (b_l + b_r) / 4`, `c_t = (b_l - b_r) / 4`: two wheels that
/// end the step alike (both free, both held) leave the modes apart; one
/// held while the other turns couples them (APE-276).
#[derive(Debug, Clone, Copy)]
struct DiffStep {
    /// `K theta + KK r0`, `dK theta_d`: the static parts of `T`.
    k_theta: f64,
    dk_theta_d: f64,
    /// `P = dK theta + K theta_d + Qd r0`: the static part of `D`.
    p: f64,
    /// `T`'s coefficients of `r` and `r_d`: `KK = (K dt / 2 + C) / 2`,
    /// `Qt = dK dt + dC`; `D`'s: `Qd = (dK dt / 2 + dC) / 2`, `Kd = K dt +
    /// C`.
    kk: f64,
    qt: f64,
    qd: f64,
    kd: f64,
    /// The common-mode twist rate at the start of the step.
    rate0: f64,
    /// Unequal shafts: the modes are coupled.
    coupled: bool,
    spider_inertia: f64,
    spider_omega: f64,
    /// The wheels' end of the step: `a_bar`, `a_half`, `c_d`, `c_t`.
    mean_free: f64,
    half_free: f64,
    c_d: f64,
    c_t: f64,
    dt: f64,
}

/// A driven wheel's spin at the end of the step, `a + b T` for the torque
/// `T` its shaft puts on it, under its road load and Coulomb friction
/// (brake and rolling resistance) as the wheel integrates them
/// ([`crate::Wheel::integrate_spin`]).
#[derive(Debug, Clone, Copy, PartialEq)]
struct WheelEnd {
    a: f64,
    b: f64,
}

impl WheelEnd {
    /// A wheel spinning at `omega` [rad/s] under road load `load` [N m],
    /// of `inertia` [kg m^2], its `friction` [N m] in the state `hold`.
    fn new(omega: f64, load: f64, inertia: f64, friction: f64, hold: WheelHold, dt: f64) -> Self {
        match hold {
            WheelHold::Free => Self { a: omega - dt * load / inertia, b: dt / inertia },
            WheelHold::Held => Self { a: 0.0, b: 0.0 },
            WheelHold::Slipping(sign) => Self { a: omega - dt * (load + sign * friction) / inertia, b: dt / inertia },
        }
    }
}

impl DiffStep {
    /// `rate0`: the common-mode twist rate at the start of the step;
    /// `wheels`: the left and right wheels' ends of the step.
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

    /// The step's `D = d0 + d1 rate + d2 T`, `rate` the common-mode twist
    /// rate at the end of the step and `T` the common-mode shaft torque.
    fn diff_torque(&self, clutch: DiffClutch) -> (f64, f64, f64) {
        let dt = self.dt;
        let jd = self.spider_inertia;
        // The wheels' part: their speed difference at the end of the step
        // with D (and, ending it unlike, T) on them, and the side gears
        // turning with the carrier: r_d = -hs'.
        let r = -self.half_free;
        let den = 1.0 + self.kd * self.c_d;
        match clutch {
            DiffClutch::Free(f) if jd == 0.0 => (f, 0.0, 0.0),
            DiffClutch::Free(f) => {
                // Spider gears: Jd (wd' - wd) = dt (F - D), r_d = wd' - hs'.
                let r = r + self.spider_omega + dt * f / jd;
                let den = den + self.kd * dt / jd;
                ((self.p + self.kd * r) / den, self.qd / den, -self.kd * self.c_t / den)
            }
            DiffClutch::Held => ((self.p + self.kd * r) / den, self.qd / den, -self.kd * self.c_t / den),
        }
    }

    /// The step's common-mode shaft torque `T = s0 + kke rate`.
    fn shaft_torque(&self, clutch: DiffClutch) -> (f64, f64) {
        if !self.coupled {
            return (self.k_theta, self.kk);
        }
        // T = K theta + KK r0 + dK theta_d + KK rate + Qt theta_d', with
        // theta_d' = (D - P - Qd rate) / Kd.
        let (d0, d1, d2) = self.diff_torque(clutch);
        let own = 1.0 - self.qt * d2 / self.kd;
        (
            (self.k_theta + self.dk_theta_d + self.qt * (d0 - self.p) / self.kd) / own,
            (self.kk + self.qt * (d1 - self.qd) / self.kd) / own,
        )
    }

    /// The axle's input (carrier) speed at the end of the step for its
    /// common-mode shaft torque `T`: `u = alpha + beta T`, its wheels'
    /// inertia (and friction) and its spring implicit. `u = rate + wm'`,
    /// `rate = (T - s0) / kke` and `wm' = a_bar + c_d T + c_t D`.
    fn response(&self, clutch: DiffClutch) -> (f64, f64) {
        let (s0, kke) = self.shaft_torque(clutch);
        let (d0, d1, d2) = self.diff_torque(clutch);
        let g = 1.0 + self.c_t * d1;
        (self.mean_free + self.c_t * d0 - g * s0 / kke, g / kke + self.c_d + self.c_t * d2)
    }

    /// The differential mode at the end of the step for common-mode twist
    /// rate `rate` and shaft torque `shaft`: `D`, the clutches' torque `F`
    /// on it, and the spider speed.
    fn solve(&self, clutch: DiffClutch, rate: f64, shaft: f64) -> (f64, f64, f64) {
        let (d0, d1, d2) = self.diff_torque(clutch);
        let d = d0 + d1 * rate + d2 * shaft;
        // theta_d' and the wheels' speed difference at the end of the step.
        let twist_rate = (d - self.p - self.qd * rate) / self.kd;
        match clutch {
            // Held: the side gears stop about the carrier; what that takes.
            DiffClutch::Held => (d, d - self.spider_inertia * self.spider_omega / self.dt, 0.0),
            DiffClutch::Free(f) => (d, f, twist_rate + self.half_speed(shaft, d)),
        }
    }

    /// The wheels' end-of-step half speed difference for shaft torques `T`
    /// and `D` [rad/s].
    fn half_speed(&self, shaft: f64, diff: f64) -> f64 {
        self.half_free + self.c_t * shaft + self.c_d * diff
    }

    /// The wheels' end-of-step mean speed for shaft torques `T` and `D`
    /// [rad/s].
    fn mean_speed(&self, shaft: f64, diff: f64) -> f64 {
        self.mean_free + self.c_d * shaft + self.c_t * diff
    }

    /// The common and differential modes move each other: unequal shafts,
    /// or the wheels ending the step unlike (one held by its brake).
    fn modes_coupled(&self) -> bool {
        self.coupled || self.c_t != 0.0
    }
}

impl Drivetrain {
    /// Engine idling, first gear selected (the automatic clutch is open at
    /// idle, so the car does not creep), auto-start on.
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
            ambient: ZERO_CELSIUS + 20.0,
            since_tdc: 0.0,
            wheel_friction: [0.0; 4],
            charges,
        }
    }

    /// The engine's oil and coolant temperature [K].
    pub fn oil_temperature(&self) -> f64 {
        self.oil_temperature
    }

    /// Set the oil and coolant to `temperature` [K] (a cold start: the
    /// car has stood at that ambient). Above the thermostat it is held at
    /// [`OilParams::warm`].
    pub fn set_oil_temperature(&mut self, params: &DrivetrainParams, temperature: f64) {
        self.oil_temperature = temperature.min(params.engine.oil.warm);
    }

    /// The air the engine loses its heat to [K] (default 20 degC): a
    /// stopped engine cools towards it.
    pub fn set_ambient_temperature(&mut self, temperature: f64) {
        self.ambient = temperature;
    }

    /// The air the engine loses its heat to [K].
    pub fn ambient_temperature(&self) -> f64 {
        self.ambient
    }

    /// The Coulomb friction on each wheel's spin for the next step [N m],
    /// [FL, FR, RL, RR]: its brake and rolling resistance, the clamp the
    /// wheels integrate with ([`crate::Wheel::integrate_spin`]). The step
    /// solves the driveline with it, so a braked axle held at rest holds
    /// the shafts' wind-up (APE-261: without it the solve let the wheels
    /// spin up under the road's torque, and at 360 Hz the gear node felt
    /// none of a wound shaft's torque). Zero unless set.
    pub fn set_wheel_friction(&mut self, friction: [f64; 4]) {
        self.wheel_friction = friction.map(|f| f.max(0.0));
    }

    /// Stop the engine (switched off: dead and still, as parked). The
    /// starter, or auto-start, brings it back.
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

    /// Crank speed averaged over the last firing interval [rpm]: what the
    /// ECU counts (see [`DrivetrainOutput::mean_rpm`]); [`Self::rpm`]
    /// without `[engine.compression]` or before the first step.
    pub fn mean_rpm(&self, params: &DrivetrainParams) -> f64 {
        let mean = params.engine.compression.as_ref().and_then(|c| self.sweeps.mean(CYCLE / f64::from(c.cylinders)));
        mean.map_or(self.rpm(), |w| w / RPM_TO_RAD_S)
    }

    /// Gearbox input shaft speed [rpm].
    pub fn input_rpm(&self) -> f64 {
        self.input_omega / RPM_TO_RAD_S
    }

    /// Crank angle [rad, 0..4 pi]: 0 at cylinder 1's compression top dead
    /// centre (see [`CompressionParams`]).
    pub fn crank_angle(&self) -> f64 {
        self.crank_angle
    }

    /// Impulse [N m s at the carrier] and energy [J] of the last dog
    /// engagement or bounce, held until the next
    /// ([`DrivetrainOutput::dog_impulse`] and `dog_energy` are per step).
    pub fn last_dog(&self) -> (f64, f64) {
        self.last_dog
    }

    /// How many times the dogs have bounced out so far.
    pub fn dog_bounces(&self) -> u32 {
        self.dog_bounces
    }

    /// How many times a barrel shift's dogs have ratcheted so far.
    pub fn dog_ratchets(&self) -> u32 {
        self.dog_ratchets
    }

    /// H-pattern: the lever is still in the slot whose dogs bounced out,
    /// the box in neutral (see [`DrivetrainOutput::knocked_out`]).
    pub fn knocked_out(&self) -> bool {
        self.bounced_slot.is_some() && self.bounced_slot == self.lever
    }

    /// Each axle's spider speed, front and rear [rad/s] (see
    /// [`DrivetrainOutput::spider_omega`]).
    pub fn spider_omegas(&self) -> [f64; 2] {
        self.axles.map(|a| a.spider_omega)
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
        self.engine = if self.fuel { EngineState::Running } else { EngineState::Stalled };
        self.bounced_slot = None;
        if self.lever.is_some() {
            self.lever = Some(gear);
        }
        let idle = params.engine.idle_rpm * RPM_TO_RAD_S;
        self.omega = self.input_omega.max(idle);
        self.sweeps = Sweeps::new();
    }

    /// Sequential shift requests (ignored in H-pattern mode and while a
    /// shift is in progress).
    pub fn shift_up(&mut self, params: &DrivetrainParams) {
        self.request_shift(params, true);
    }

    pub fn shift_down(&mut self, params: &DrivetrainParams) {
        self.request_shift(params, false);
    }

    fn request_shift(&mut self, params: &DrivetrainParams, up: bool) {
        // One shift at a time, and not until the last one has fully bitten:
        // stops a held paddle (or a still-high rpm) from chaining shifts.
        if self.lever.is_some() || self.shift.is_some() || self.since_engage < params.gearbox.engage_time {
            return;
        }
        let n = params.forward_gears();
        let slow = self.gear_node_omega.abs() < SEQUENTIAL_LOCKOUT_SPEED;
        let target = match (up, self.gear) {
            (true, g) => (g + 1).min(n),
            (false, g) if g > 1 => g - 1,
            // First to neutral, neutral to reverse: only nearly stopped.
            (false, g) if slow => (g - 1).max(REVERSE),
            (false, g) => g,
        };
        if target != self.gear {
            self.shift = Some(Shift { target, up, remaining: params.gearbox.shift_time });
            self.gear = NEUTRAL;
        }
    }

    /// H-pattern lever position (-1 reverse, 0 neutral, 1.. gears), set every
    /// step while a shifter is in use; None returns to sequential mode with
    /// whatever gear is engaged.
    pub fn set_lever(&mut self, params: &DrivetrainParams, lever: Option<i32>) {
        self.lever = lever.map(|g| g.clamp(REVERSE, params.forward_gears()));
        if self.lever.is_some() {
            self.shift = None;
        } else {
            self.bounced_slot = None;
        }
    }

    /// Whether the dogs of `target` can go in now (H-pattern).
    fn can_engage(&self, params: &DrivetrainParams, target: i32, clutch_pedal: Option<f64>) -> bool {
        // Reverse is a sliding idler with no dogs to match: like the
        // sequential box, it only goes in nearly stopped.
        if target == REVERSE && self.gear_node_omega.abs() >= SEQUENTIAL_LOCKOUT_SPEED {
            return false;
        }
        let Some(pedal) = clutch_pedal else {
            return true; // no clutch pedal: aided, the auto clutch handles it
        };
        if params.pedal_engagement(pedal) <= DOG_FREE_ENGAGEMENT {
            return true;
        }
        // Clutch engaged: the input shaft turns with the engine, and the
        // dogs only go in with the speeds across them matched.
        let across = self.input_omega - params.overall_ratio(target) * self.gear_node_omega;
        across.abs() < DOG_MATCH_RPM * RPM_TO_RAD_S
    }

    /// The dogs of the (new) current gear go in: the input shaft and the
    /// gear node exchange momentum so that the input turns at `G wg`. Or,
    /// if that plastic impact would lose more than the faces can take
    /// (H-pattern: `dog_bounce_energy`; sequential through a barrel:
    /// `barrel.ratchet_energy`), they pass the impulse of one at the limit
    /// and bounce out (or ratchet over the faces): the box is back in
    /// neutral.
    fn engage_dogs(&mut self, params: &DrivetrainParams) -> Engagement {
        let g = params.overall_ratio(self.gear);
        let ii = params.gearbox.input_inertia;
        let ig = params.driveline.inertia;
        // Speed across the dogs and the two inertias in series, at the input
        // shaft: the energy a plastic engagement loses.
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

    /// Advance one step. `wheel_omegas`, `load_torques` and
    /// `wheel_inertias` are each wheel's [FL, FR, RL, RR] spin rate, road
    /// load torque (from [`crate::Wheel::load_torque`]) and spin inertia;
    /// only the driven wheels' are read. Returns the drive torque to apply to each
    /// wheel this step. Call [`Self::integrate_twist`] once the wheels have
    /// integrated.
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

        // Gear selection.
        let before = self.gear;
        let mut cutting = false;
        let mut blipping = false;
        // A sequential shift's dogs meeting this step: whether it is an upshift.
        let mut barrel_up = None;
        // A barrel downshift's blip: the engine speed the lower gear wants.
        let mut blip_to = None;
        if let Some(target) = self.lever {
            if self.bounced_slot.is_some_and(|s| s != target) {
                self.bounced_slot = None; // the lever has left the slot it was knocked out of
            }
            if target != self.gear {
                self.gear = NEUTRAL; // the lever has left the slot
                if target != NEUTRAL && self.bounced_slot != Some(target) {
                    if self.can_engage(params, target, clutch_pedal) {
                        self.gear = target;
                        // With a pedal the driver owns the clutch; without
                        // one, ramp it in like an aided sequential shift.
                        self.since_engage = if clutch_pedal.is_some() { f64::INFINITY } else { 0.0 };
                        self.clutch_ramp = true;
                    } else {
                        grinding = true;
                    }
                }
            }
        } else if let Some(mut s) = self.shift {
            s.remaining -= dt;
            // Through a barrel a downshift waits (up to `blip_wait`) for the
            // blip to bring the engine up to the lower gear's speed.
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
                // The barrel has the new gear's dogs at their faces.
                self.gear = s.target;
                self.shift = None;
                self.since_engage = 0.0;
                // A flat shift keeps the clutch closed; the aided mode
                // without a barrel ramps it back in.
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
                // Ratcheted over the faces: the barrel keeps the dogs
                // pressed at the next ones, the cut or blip still on.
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
            self.engine = EngineState::Stalled; // starved: no combustion
        }
        let p = &params;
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
        let ramp = if self.clutch_ramp && p.gearbox.engage_time > 0.0 {
            (self.since_engage / p.gearbox.engage_time).min(1.0)
        } else {
            1.0
        };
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
        // The ECU's limiter and idle governor go by its mean speed over a
        // firing interval, not the crank's swing within one.
        let ecu_rpm = self.mean_rpm(params);
        let limiter = ecu_rpm >= p.engine.rev_limit_rpm;
        // Idle governor: proportional, ~25 rpm droop, ~30 ms time constant.
        // Cold, the ECU fast-idles and lets the idle air valve open wider
        // (same gain, up to the thicker oil's friction times the warm
        // limit), both exactly as warm at the thermostat.
        let oil = &p.engine.oil;
        let idle_target = p.engine.idle_rpm * oil.idle_factor(self.oil_temperature);
        let authority = (0.5 * oil.friction_factor(self.oil_temperature)).min(1.0);
        let idle_assist = ((idle_target - ecu_rpm) / 100.0 * 0.5).clamp(0.0, authority);
        let mut th = throttle.clamp(0.0, 1.0).max(idle_assist);
        if blipping {
            // Through a barrel the blip is rev-matched (an auto-blipper:
            // full throttle until ~200 rpm short of the lower gear's speed);
            // otherwise half throttle.
            th = match blip_to {
                Some(w) => th.max(((w - self.omega) / (200.0 * RPM_TO_RAD_S)).clamp(0.0, 1.0)),
                None => th.max(0.5),
            };
        }
        if cutting || limiter {
            th = 0.0;
        }
        // Cold oil is thick: more friction (exactly 1 warm).
        let friction = p.friction_torque(rpm) * p.engine.oil.friction_factor(self.oil_temperature);
        let (engine_torque, indicated) = if self.engine == EngineState::Stalled {
            // Dead engine: friction only, smoothed through zero speed.
            (-friction * (self.omega / DRAG_SMOOTHING).tanh(), 0.0)
        } else {
            let indicated = th * (p.full_throttle_torque(rpm) + friction);
            (indicated - friction, indicated)
        };
        // Not firing: the cylinders' gas forces, averaged over the angle the
        // crank sweeps this step.
        let compression = match &p.engine.compression {
            Some(c) if self.engine == EngineState::Stalled => Some(c.gas_torque(self.crank_angle, self.omega * dt, &self.charges)),
            _ => None,
        };
        // Firing: the gas torque about the mean, averaged over the sweep
        // (the intake's pressure from the throttle, ~0.25 bar closed, and
        // a turbo's boost).
        let firing = match &p.engine.compression {
            Some(c) if c.firing_pulses && self.engine != EngineState::Stalled => {
                let peak = p.engine.torque_curve.iter().map(|q| q[1]).fold(0.0, f64::max);
                let intake = c.intake(th, p.full_throttle_torque(rpm) / peak);
                c.firing_ripple(self.crank_angle, self.omega * dt, indicated, intake)
            }
            _ => 0.0,
        };
        let crank_torque = match compression {
            Some(gas) => engine_torque + starter_torque + gas,
            None => engine_torque + starter_torque + firing,
        };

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

        // Each driven axle's differential mode over the step, its wheels'
        // ends as the solve sees them under their friction (`holds`, each
        // wheel's): held at rest (no speed to change, as if of infinite
        // inertia), or slipping with the friction added to the road's load.
        let diffs_for = |holds: [WheelHold; 4]| -> [DiffStep; 2] {
            std::array::from_fn(|x| {
                let (l, r) = (2 * x, 2 * x + 1);
                let wheels = [l, r].map(|j| {
                    WheelEnd::new(wheel_omegas[j], load_torques[j], wheel_inertias[j], self.wheel_friction[j], holds[j], dt)
                });
                // The twist rate now: from the gear node to the wheels;
                // through a centre differential (massless, no speed of its
                // own between steps) the rate the last step ended on.
                let rate0 =
                    if d.layout == DriveLayout::All { self.axles[x].rate } else { wg - 0.5 * (wheel_omegas[l] + wheel_omegas[r]) };
                DiffStep::new(&p.axle(x), &self.axles[x], rate0, wheels, dt)
            })
        };
        let lsds = [0, 1].map(|x| p.axle(x).lsd.filter(|_| d.layout.drives(x)));

        // The whole driveline for a state of each axle's differential
        // clutches and each wheel's friction: each axle's carrier speed at
        // the end of the step is u = alpha + beta T, T its shaft torque
        // ([`DiffStep::response`]).
        type Solution = (f64, f64, f64, f64, [f64; 2], [f64; 2], (f64, bool));
        let solve = |clutches: [DiffClutch; 2], diffs: &[DiffStep; 2]| -> Solution {
            let mut axle_torques = [0.0; 2];
            let mut axle_omegas = [0.0; 2];
            let mut centre = (0.0, false);
            let (clutch, tg, input_drag, shaft) = match (d.layout, &p.centre_diff) {
                (DriveLayout::All, Some(cd)) => {
                    // Each axle's output speed at the end of the step is
                    // linear in its torque: u = alpha + beta T (its wheels'
                    // inertia, then its spring, implicit). The front's
                    // referred to the centre through its ratio rho: u = rho
                    // u_front, T_front = rho T, so alpha and beta scale by
                    // rho and rho^2.
                    let rho = cd.front_ratio;
                    let ((alpha_f, beta_f), (alpha_r, beta_r)) = (diffs[0].response(clutches[0]), diffs[1].response(clutches[1]));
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
                        if h.4.abs() <= capacity {
                            (h, true)
                        } else {
                            // Slipping changes Tin, and with it the
                            // capacity: slip at the capacity of the
                            // solution's own Tin (no more than holding
                            // would take).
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
                    // The gear node drives the carrier: u = wg + dt (Tg - T
                    // - drag) / Ig = alpha + beta T.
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
        // An axle's common-mode twist rate at the end of the step, from its
        // shaft torque.
        let rate = |diff: &DiffStep, clutch: DiffClutch, torque: f64| {
            let (s0, kke) = diff.shaft_torque(clutch);
            (torque - s0) / kke
        };
        // Each driven wheel under its friction for a solution: held if the
        // friction can stop it by the end of the step (its speed then, free
        // of the friction, within the friction's reach), otherwise
        // slipping against it; exactly the wheel's own clamp.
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

        // Limited-slip differentials first try to hold their side gears to
        // the carrier; one that cannot (the transfer that takes beyond its
        // capacity at this step's shaft torque) slips at its capacity. With
        // unequal shafts, or its wheels ending the step unlike (one held by
        // its brake, the other turning), that changes the shaft torque, and
        // so the capacity: iterate the transfer until it is the capacity at
        // its own solution's shaft torque (each such axle in turn, until
        // neither moves).
        let lsd_capacity = |x: usize, shaft: f64| {
            lsds[x].map_or(0.0, |lp| lp.preload + if shaft >= 0.0 { lp.power_ramp } else { lp.coast_ramp } * shaft.abs())
        };
        let lsd_clutches = |diffs: &[DiffStep; 2], mut solution: Solution| {
            let mut clutches = lsds.map(|l| if l.is_some() { DiffClutch::Held } else { DiffClutch::Free(0.0) });
            // A slipping axle: the transfer's sign, most and value.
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
            // Equal shafts and wheels alike alone: the transfer leaves the
            // shaft torques as they were. Otherwise every slipping axle
            // (through the centre one's transfer moves the other's shaft
            // torque too).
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

        // The wheels' friction is a Coulomb clamp like the clutches': solve,
        // classify each wheel from the solution, and again until none
        // changes; then the limited-slip clutches for those wheels (from
        // held), and if that moves a wheel to another state, all of it
        // again with those clutches (one or two solves mostly; the
        // classification is the wheels' own, exactly).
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
                break first; // nothing more to decide
            }
            let base = if clutches == held { first } else { solve(held, &diffs) };
            let (next, solution) = lsd_clutches(&diffs, base);
            // The same clutches as the wheels were classified with: done.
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
            grinding,
            cranking,
            ..Default::default()
        };
        self.gear_node_omega = wg + (tg - shaft - drag) / ig * dt;
        let start_omega = self.omega;
        self.omega += (crank_torque - clutch) / ie * dt;
        self.input_omega = if in_gear { g * self.gear_node_omega } else { self.input_omega + (clutch - input_drag) / ii * dt };
        self.last_clutch_torque = clutch;
        out.clutch_slip_rpm = (self.omega - self.input_omega) / RPM_TO_RAD_S;
        if in_gear {
            out.loss_power = (clutch * g - tg) * self.gear_node_omega;
        }
        out.loss_power += drag * self.gear_node_omega + input_drag * self.input_omega;

        // Each driven axle's differential: its shafts' torques differ by D
        // (an open differential with equal shafts and massless gears: none;
        // a limited-slip one's transfer twice over).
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

        // The crank turns; a cylinder reaching its compression top dead
        // centre this step can fire. Running, it sweeps its mean speed over
        // the step, the trapezoid of the start and end speeds: the angle
        // its kinetic energy took the step's torque over. On the end speed
        // (APE-253) the firing pulses' work, zero over the angle swept, put
        // in less than nothing: they accelerate the crank, so its end speed
        // ran ahead of its mean while they pushed and lagged while they
        // pulled, losing ~T^2 dt / 2 Ie (AV-21: 1.3 kW at 1 kHz, 24 ms from
        // 37 to 55 m/s in fourth). Dead, it sweeps on its end speed: rocking
        // on a cylinder's compression, the gas torque at the start of the
        // step is a stiff spring, and only the end speed (symplectic) keeps
        // that from gaining energy.
        // With it, the mean speed over the firing interval it ends [rad/s].
        let swept = if self.engine == EngineState::Stalled { self.omega * dt } else { 0.5 * (start_omega + self.omega) * dt };
        let tdc = p.engine.compression.as_ref().map(|c| {
            let every = CYCLE / f64::from(c.cylinders);
            let before = (self.crank_angle / every).floor();
            if ((self.crank_angle + swept) / every).floor() > before {
                // The share of the step before top dead centre.
                let share = ((before + 1.0) * every - self.crank_angle) / swept;
                let interval = self.since_tdc + share * dt;
                self.since_tdc = (1.0 - share) * dt;
                Some(every / interval)
            } else {
                self.since_tdc += dt;
                None
            }
        });
        // The cylinders' charges follow the crank: over top and bottom
        // dead centres, then leaking towards the air's.
        if let Some(c) = &p.engine.compression {
            c.sweep_charges(self.crank_angle, swept, &mut self.charges);
        }
        self.crank_angle = (self.crank_angle + swept).rem_euclid(CYCLE);
        if let Some(c) = &p.engine.compression {
            c.leak(self.crank_angle, dt, &mut self.charges);
        }
        out.crank_angle = self.crank_angle;
        self.sweeps.push(swept, dt);

        // Engine state. Dies when dragged below 30 % of idle; a dead engine
        // being cranked catches above the firing speed and runs once it is
        // past half idle (or bump-starts there).
        let w = self.omega;
        let fire = st.fire_rpm * RPM_TO_RAD_S;
        // With compression a cylinder fires at its top dead centre if the
        // crank turned fast enough over the interval it drew in and
        // compressed its charge (APE-259; at the slowest point of the
        // swing before, which kept the FF1600 from starting at 0 degC). The
        // first compression from rest is slow over its interval: it does
        // not fire. Caught, it dies again (the starter let go) if the next
        // interval is slower than that, or it stops.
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
        // Firing, the cylinders draw in a fresh charge each cycle: the dead
        // engine's leak starts from there when it dies.
        if let Some(c) = &p.engine.compression
            && self.engine != EngineState::Stalled
        {
            self.charges = c.fresh_charges(self.crank_angle);
        }
        // The engine's heat (its friction's work, when the wheels drive it)
        // warms the oil and coolant up to the thermostat; they lose heat to
        // the air. Warm and making more than it loses, it stays exactly warm.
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
        out
    }

    /// Advance the half-shaft twists with the wheels' speeds [FL, FR, RL,
    /// RR] after they have integrated this step (implicit: the gear node,
    /// and the centre differential's outputs, are already at their
    /// end-of-step speeds).
    pub fn integrate_twist(&mut self, params: &DrivetrainParams, wheel_omegas: [f64; 4], dt: f64) {
        apex_core::profile_scope!("drivetrain twist");
        let layout = params.driveline.layout;
        // `x` picks the axle's state, its parameters and its two wheels.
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
            // On the step's mean rate (APE-262: on its end rate, backward
            // Euler, the spring added K dt of damping, 75 % on top of the
            // AV-21's own at 1 kHz).
            let mean_rate = 0.5 * (a.start_rate + rate);
            a.rate = rate;
            let twist_before = a.twist;
            a.twist += mean_rate * dt;
            let mid_twist = 0.5 * (twist_before + a.twist);
            // Differential mode: side gears held to the carrier by the LSD;
            // spinning up or down on what acts on them (with inertia); or,
            // massless, the shafts' torques differing by exactly the
            // clutches' (an open differential with equal shafts: none, so
            // the two stay equally wound).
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
                // The step has already spun the spiders on what acted on
                // them: Jd (wd' - wd) = dt (F - D).
                a.twist_diff + (a.spider_omega - half_speed) * dt
            } else if dk == 0.0 && dc == 0.0 {
                (f * dt + c * a.twist_diff) / (k * dt + c)
            } else {
                // dK theta_bar + dC r_bar + K theta_d + C theta_d' = F, the
                // common mode at the step's midpoint.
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

/// A clutch slipping at a capacity that depends on the solution it slips
/// in: `solve(c)` gives the capacity at the solution with the clutch
/// transferring `c` (>= 0), and that solution. Finds `c = capacity(c)` in
/// [0, `most`] by secant steps from `start`, the capacity at the held
/// solution; the solution is piecewise linear in `c`, so this takes two
/// to five solves. Returns the solution at the last `c` tried.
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

    /// The drivetrain with its own parameters, as these tests step it: the
    /// state ([`super::Drivetrain`]) borrows them in each call, which the
    /// car does from its model (APE-392). Derefs to the state for its
    /// getters and fields.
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

    /// [`params`] with the engine giving its mean torque only: for checks
    /// of the driveline's own steady and transient response, which the
    /// firing pulses (on by default, APE-245) would ripple.
    fn smooth() -> DrivetrainParams {
        let mut p = params();
        p.engine.compression.as_mut().unwrap().firing_pulses = false;
        p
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
        shunt_of(smooth(), gear, h)
    }

    /// The shunt of `p`'s driveline; with unequal shafts (and an open
    /// differential) the model's spring is the two in series, its damper
    /// in proportion.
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
            // Overshoot: the tip-in rings above the new steady torque.
            let last = *shaft.last().unwrap();
            let peak = shaft.iter().copied().fold(f64::MIN, f64::max);
            assert!(peak > 1.2 * last, "gear {gear}: peak {peak:.0} vs settled {last:.0} N m");
        }
        // Placeholder car: ~5.5 Hz in first, ~14 Hz in fourth.
        let (f1, ..) = shunt(1, 1e-3);
        assert!((4.0..8.0).contains(&f1), "first gear shunt {f1:.2} Hz");
    }

    /// Damping ratio of a ringing trace from the log decrement of its
    /// first four peaks about where it settles (its last 0.3 s).
    fn damping_ratio(trace: &[f64], h: f64) -> f64 {
        let tail = (0.3 / h) as usize;
        let settled = trace[trace.len() - tail..].iter().sum::<f64>() / tail as f64;
        let x: Vec<f64> = trace.iter().map(|s| s - settled).collect();
        let peaks: Vec<f64> =
            (1..x.len() - 1).filter(|&i| x[i] > x[i - 1] && x[i] >= x[i + 1] && x[i] > 0.0).map(|i| x[i]).take(4).collect();
        let n = peaks.len() - 1;
        let delta = (peaks[0] / peaks[n]).ln() / n as f64;
        delta / (4.0 * PI * PI + delta * delta).sqrt()
    }

    /// The shunt rings at the same frequency and dies as fast at 1 kHz and
    /// 360 Hz, damped by the shafts' own damping and no more (APE-262: the
    /// backward-Euler spring added `K dt`, first gear at 0.029 / 0.060 at
    /// 1 kHz / 360 Hz against 0.029 from `C`; now 0.011 at both, the
    /// engine's torque rising with speed taking some back).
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
        // Engine braking: the wheels drive the engine, which absorbs only
        // eta of what the wheels give up.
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
        // The clutch locks ~0.3 s in, and the shunt that starts rings on
        // the shafts' own damping (~0.5 s to 1/e; APE-262): 2 s.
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

    /// APE-261: braked wheels held at rest hold the half-shafts' wind-up.
    /// The tires lean on the wheels (the road's torque on them), the brakes
    /// hold them; the solve must see them held, or it lets them spin up
    /// under the road's torque for the step and the gear node feels too
    /// little of the wound shaft (at 360 Hz none of it, and the dead crank
    /// ran away every few seconds).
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
                    // The spring's torque, less the little the gear node
                    // and crank move in a step.
                    assert!((out.shaft_torque - wound).abs() < 0.05 * wound, "h {h}: shaft {} vs wound {wound}", out.shaft_torque);
                }
                worst = worst.max(out.shaft_torque.abs());
                // The wheels' Coulomb clamp (Wheel::integrate_spin).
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

    /// A split-mu stop in second gear, clutch engaged, the FF1600 with a
    /// clutch-pack LSD: the rear wheels on tires of `mu` [left, right],
    /// braked by `brakes` [N m], from 15 m/s. The worst difference over the
    /// stop between the solve's predicted end-of-step wheel speeds and the
    /// wheels' own integration (`Wheel::integrate_spin`'s clamp) [rad/s],
    /// and the speeds the wheels end the stop at.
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
            // A tire: its longitudinal force rises with the slip, up to mu
            // times its load; the road load on the wheel is that at its radius.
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
            // The car: the two driven tires' forces and as much again from
            // the front, braked.
            let force = -(road[0] + road[1]) / radius - 0.8 * mass * 9.81 * v.signum() * (v.abs() > 0.05) as u8 as f64;
            v = (v + force / mass * h).max(0.0);
        }
        (worst, omegas)
    }

    #[test]
    fn split_mu_stop_with_an_lsd_predicts_each_wheel_under_its_brake() {
        // Each wheel's brake clamps it in the solve (APE-276): one locked
        // while the other rolls couples the differential's modes, and the
        // LSD's transfer comes from the speeds the wheels really end at.
        // Before, the clamp was per axle and the differential mode took the
        // wheels as free: off by up to 1.1 rad/s at 1 kHz and 2.9 at 360 Hz
        // (a wheel still turning at 1 rad/s 4 s on, stopped).
        let lsd = LsdParams { preload: 40.0, power_ramp: 0.3, coast_ramp: 0.2 };
        for h in [1e-3, 1.0 / 360.0] {
            for (mu, brakes) in [([1.0, 0.3], [600.0, 600.0]), ([1.0, 1.0], [900.0, 200.0]), ([1.0, 0.2], [500.0, 900.0])] {
                let (worst, end) = split_mu_stop(lsd.clone(), mu, brakes, h);
                println!("h {h:.5}, mu {mu:?}, brakes {brakes:?}: worst prediction error {worst:.2e} rad/s, wheels end at {end:?}");
                assert!(worst < 1e-6 && end == [0.0; 2], "h {h}, mu {mu:?}, brakes {brakes:?}: {worst} rad/s, {end:?}");
            }
        }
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
        // instant jump to idle): fires within ~0.25 s (not on the first
        // compression from rest, slow over its interval),
        // idles within ~0.5 s.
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
        // (The ECU's mean: the crank swings ~16 rpm either way with the firing pulses.)
        assert!(!rig.dt.stalled() && (rig.dt.mean_rpm() / idle - 1.0).abs() < 0.04, "{} rpm", rig.dt.mean_rpm());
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
        // It lurches forward on each compression, the shaft torque swinging
        // (on average forwards), until a cylinder fires at a top dead centre
        // fast enough.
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

    /// Left wheel in the air (no load), right wheel held by the road;
    /// massless side gears.
    fn one_wheel_off(lsd: Option<LsdParams>) -> (DrivetrainOutput, [f64; 2]) {
        let mut p = params();
        p.lsd = lsd;
        p.driveline.spider_inertia = 0.0;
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
        // One wheel in the air, the other on the road: the torques and the
        // twists stay equal on both sides, whatever the wheel speeds do
        // (massless side gears).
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
        // Rear wheels held by the road at different speeds (a left turn: the
        // right wheel outside), gear node driven: the side gears are held
        // together, so the shafts wind up in opposite directions at the
        // speed difference, until the transfer reaches the capacity; then
        // the LSD slips and the twist difference holds at capacity / (k/2).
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
    fn awd_shunt_rings_on_both_axles_springs() {
        // Wheels held by the road (huge inertia), a tip-in in first and
        // fourth: the shunt rings on both axles' shafts, the front's (here
        // softer, with its propshaft) referred through the front ratio; in
        // parallel through a held centre, in series through an open one.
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
                // Undamped model, within ~2 %; the rear's springs alone
                // are ~20 % low.
                assert!((f / expected - 1.0).abs() < 0.04, "{name} gear {gear}: {f:.2} Hz vs {expected:.2} Hz (rear alone {one_axle:.2})");
            }
        }
    }

    /// Split-mu launch through a clutch-pack centre (40 % front, 50 N m +
    /// 0.3 / 0.1, as chassis-rig's AWD variant): fronts on ice, rears
    /// gripping, the engine clutch closing on the automatic. Each step's
    /// largest relative gap between the centre's transfer while it slips
    /// and its capacity at that step's own input torque; and the steps it
    /// slipped.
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
        // The capacity is taken at the input torque of the solution it
        // slips in (a coupled solve), not the held one's: exact each step.
        let p = awd(CentreDiffParams { preload: 50.0, power_ramp: 0.3, coast_ramp: 0.1, ..CentreDiffParams::open(0.4) });
        for h in [1e-3, 1.0 / 360.0] {
            let (worst, slipping) = split_mu_centre(&p, h);
            assert!(slipping > 100, "h {h}: slipped only {slipping} steps");
            assert!(worst < 1e-6, "h {h}: transfer {:.3} % off its capacity", worst * 100.0);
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

    // ------------------------------------------------------------ APE-75

    /// The FF1600 as before APE-75's data: massless side gears, no
    /// compression, no dog limit.
    fn plain() -> DrivetrainParams {
        let mut p = params();
        p.driveline.spider_inertia = 0.0;
        p.engine.compression = None;
        p.gearbox.dog_bounce_energy = None;
        p
    }

    /// Shaft-torque and twist outputs of a run on a one-wheel-off rig in
    /// second with an LSD, H-pattern shifts and a stall: for comparing
    /// drivelines bit for bit.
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
        // `stiffness = [k/2, k/2]` is `stiffness = k`; equal lengths and
        // diameters too. And every layout with an LSD.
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
        // A thicker long shaft: d^4 / L.
        p.driveline.shaft_diameters = Some([0.025, 0.03]);
        let [.., l, r] = p.shaft_stiffness();
        let expected = (0.025f64.powi(4) / 0.4) / (0.03f64.powi(4) / 0.7);
        assert!((l / r - expected).abs() < 1e-12, "{l} {r}");
        // Damping goes with the stiffness; given each, it is each.
        let ax = p.axle(1);
        assert!((ax.damping[0] / ax.damping[1] - expected).abs() < 1e-12);
        p.driveline.shaft_lengths = None;
        p.driveline.shaft_diameters = None;
        p.driveline.stiffness = PerShaft::Each([8000.0, 2000.0]);
        assert_eq!(p.axle(1).damping, [16.0, 4.0]);
        // Through an open differential the two are in series.
        assert!((p.common_stiffness() - 4.0 * 8000.0 * 2000.0 / 10000.0).abs() < 1e-9);
    }

    #[test]
    fn unequal_shafts_through_an_open_diff_take_equal_torques_and_wind_up_in_series() {
        // Rear and front drive, road-held wheels: each wheel gets half the
        // torque every step, the long shaft winds up 1.75 times as far, and
        // the shunt rings on the two shafts in series.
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
                // 6 s: the shunt rings on the shafts' own damping alone
                // (APE-262), ~0.5 s to 1/e in second.
                for _ in 0..(6.0 / h) as usize {
                    let out = rig.step(0.6, None, [0.0; 4], h);
                    assert_eq!(out.wheel_torques[x], out.wheel_torques[x + 1]);
                }
                let tw = rig.dt.twists();
                // Exact at rest; the twists still creep as the engine's
                // torque moves, and the common mode at the step's midpoint
                // against the differential mode at its end puts that a hair
                // off (2e-6 at 360 Hz).
                assert!(tw[x] > 0.01 && (tw[x + 1] / tw[x] - 1.75).abs() < 1e-5, "{layout:?} h {h}: {tw:?}");
            }
        }
        // Equal shafts of the same total ring higher (in parallel).
        let (equal, ..) = shunt_of(plain(), 1, 1e-3);
        let mut p = plain();
        p.driveline.shaft_lengths = Some([0.4, 0.7]);
        let (unequal, ..) = shunt_of(p, 1, 1e-3);
        assert!(unequal < 0.98 * equal, "{unequal:.2} vs {equal:.2} Hz");
    }

    #[test]
    fn a_held_lsd_with_unequal_shafts_splits_a_step_by_their_stiffness() {
        // The side gears held to the carrier: both shafts wind up alike, so
        // the stiff one carries more, the LSD moving the difference.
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
        // All-wheel drive, the front axle's shafts unequal behind its own
        // held LSD, through a held centre: the same split at the front.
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
        // One wheel in the air: once it slips, it stays slipping with the
        // transfer at its capacity, taken at the shaft torque of the
        // solution it slips in (a coupled solve, APE-244: the held
        // solution's was ~1 % off), at either step size.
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
        // One wheel in the air, open differential with heavy spider gears:
        // the shafts' torques differ by what accelerates them, exactly,
        // every step; the spiders spin at the wheels' half difference plus
        // the twists'. Light ones behave as massless.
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
                // The free wheel spins up, the spiders with it.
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
        // Kent: ~90 N m against, ~63 with it, twice a revolution.
        assert!((-95.0..-85.0).contains(&lo) && (55.0..70.0).contains(&hi), "{lo:.1} .. {hi:.1} N m");
        for a in angles.step_by(97) {
            let numeric = (c.work(a + 1e-6) - c.work(a - 1e-6)) / 2e-6;
            assert!((numeric - c.torque(a)).abs() < 1e-3, "at {a:.3}: {numeric} vs {}", c.torque(a));
        }
        // None at the top and bottom dead centres.
        for k in 0..8 {
            assert!(c.torque(f64::from(k) * PI).abs() < 1e-9, "{}", c.torque(f64::from(k) * PI));
        }
        // A cycle loses each cylinder's net work, from any angle.
        for a in [0.0, 0.7, 5.0] {
            let cycle = c.work(a + CYCLE) - c.work(a);
            assert!((cycle - 4.0 * c.cycle_work()).abs() < 1e-9, "{cycle}");
        }
        assert!((-35.0..-25.0).contains(&c.cycle_work()), "{}", c.cycle_work());
        assert!((17e5..18e5).contains(&c.peak_pressure()), "{} Pa", c.peak_pressure());
        // The step's torque does the work over its sweep, fresh charges
        // as the work's; the charges past it are the fresh ones there.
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
        // Leaked down to the air's pressure, a crank at rest holds nothing.
        for a in [0.3, 1.0, 2.5, 7.0] {
            assert!(c.gas_torque(a, 0.0, &c.leaked_charges(a)).abs() < 1e-9);
        }
    }

    /// Cranks the FF1600 from rest on the starter, clutch pressed, for
    /// `seconds`: the rpm trace, and the time and speed it first ran.
    fn crank(p: DrivetrainParams, fuel: bool, seconds: f64, h: f64) -> (Vec<f64>, Option<(f64, f64, f64)>) {
        crank_with(Drivetrain::new(p), fuel, seconds, h)
    }

    /// [`crank`] from a drivetrain as given (say with cold oil).
    fn crank_with(mut d: Drivetrain, fuel: bool, seconds: f64, h: f64) -> (Vec<f64>, Option<(f64, f64, f64)>) {
        d.set_lever(Some(NEUTRAL));
        d.set_auto_start(false);
        d.set_fuel_supply(fuel);
        d.crank_angle = 0.4 * PI; // between compressions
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

    /// Mean cranking speed over the second second, the tank dry, oil and
    /// coolant at `oil` [K]; and when it fires with fuel [s].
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
        // The Vogel fit goes through the datasheet values.
        assert!((oil.viscosity(c(40.0)) / 95.0 - 1.0).abs() < 1e-9 && (oil.viscosity(c(100.0)) / 14.0 - 1.0).abs() < 1e-9);
        assert_eq!(oil.friction_factor(oil.warm), 1.0);
        assert_eq!(oil.friction_factor(c(120.0)), 1.0, "the thermostat holds it warm");
        // About twice the warm friction at 20 degC (Sandoval and Heywood).
        let f20 = oil.friction_factor(c(20.0));
        assert!((1.8..2.2).contains(&f20), "{f20}");
        let temps = [90.0, 40.0, 20.0, 0.0, -20.0];
        assert!(temps.windows(2).all(|w| oil.friction_factor(c(w[1])) > oil.friction_factor(c(w[0]))));
        // Cranking slows as the oil gets colder; warm and at 20 degC it
        // still fires, later when cold.
        let runs = temps.map(|t| crank_cold(c(t)));
        assert!(runs.windows(2).all(|w| w[1].0 < w[0].0), "{runs:?}");
        let (warm, cold) = (runs[0].1.expect("fires warm"), runs[2].1.expect("fires at 20 degC"));
        assert!(cold > warm, "{runs:?}");
        // Set warmer than the thermostat: held there.
        let mut d = Drivetrain::new(params());
        d.set_oil_temperature(c(130.0));
        assert_eq!(d.oil_temperature(), oil.warm);
    }

    #[test]
    fn a_cold_engine_warms_to_the_thermostat_and_stays_there() {
        // Idling in neutral from 20 degC, a tenth of the heat capacity to
        // keep the test short: the oil warms on the engine's indicated
        // power, the friction falls with it, and once warm it stays warm
        // with the friction exactly as the car file's.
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
        // Full capacity: 10x as long, ~45 min idling in neutral [est].
        assert!((60.0..400.0).contains(&t), "warm after {t:.0} s");
        for _ in 0..(10.0 / h) as usize {
            let out = d.step(0.0, None, [0.0; 4], [0.0; 4], [1.0; 4], h);
            assert_eq!(d.oil_temperature(), warm);
            assert!(!out.stalled);
        }
    }

    /// Cranks `p` with the oil and coolant at `oil` [K], fuel on, the
    /// starter let go once it catches: when it caught [s], and the ECU's
    /// mean speed over the last of `seconds` [rpm] (0 if it died).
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
        // The firing check goes by the mean cranking speed over a firing
        // interval against the ~100 rpm a petrol engine needs (APE-259):
        // it starts down to -20 degC (FF1600 mean 108 rpm cranking there,
        // ~0.7-1 s to catch) and not at -30 (39 rpm), as passenger cars'
        // published limits of about -18 to -25 degC. Before, the FF1600
        // never caught at 0 degC. Started cold it fast-idles above the warm
        // idle; warm, exactly at it.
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
        // Switched off warm in 5 degC air: the oil and coolant fall
        // exponentially to the air with the time constant C / cooling
        // (~2 h by default).
        let p = params();
        let oil = p.engine.oil.clone();
        let air = 5.0 + ZERO_CELSIUS;
        let mut d = Drivetrain::new(p.clone());
        d.set_lever(Some(NEUTRAL));
        d.set_ambient_temperature(air);
        // Idling warm in that air (and at -20 degC): it makes more heat
        // than it loses and stays exactly at the thermostat.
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
            let expected = air + (oil.warm - air) * (-f64::from(hour) * 3600.0 / tau).exp();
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
            // No fuel: it cranks on, 180-370 rpm, swinging twice a turn.
            let (rpm, fired) = crank(p.clone(), false, 2.0, h);
            assert!(fired.is_none());
            let steady = &rpm[(1.0 / h) as usize..];
            let (lo, hi) = steady.iter().fold((f64::MAX, f64::MIN), |(lo, hi), &r| (lo.min(r), hi.max(r)));
            let mean = steady.iter().sum::<f64>() / steady.len() as f64;
            assert!((160.0..220.0).contains(&lo) && (340.0..400.0).contains(&hi), "h {h}: {lo:.0}-{hi:.0} rpm");
            let swings = frequency(steady, h);
            assert!((swings / (2.0 * mean / 60.0) - 1.0).abs() < 0.1, "h {h}: {swings:.1} Hz at {mean:.0} rpm");
            means.push(mean);
            // With fuel: a cylinder fires at its top dead centre, the
            // slowest point, as soon as that is fast enough.
            let (_, fired) = crank(p.clone(), true, 1.0, h);
            let (t, rpm, angle) = fired.expect("never fired");
            let past = angle.rem_euclid(PI);
            assert!(rpm >= fire && (0.05..0.25).contains(&t) && past < rpm * RPM_TO_RAD_S * h + 1e-9, "h {h}: {t:.3} s, {rpm:.0} rpm, {past:.3} rad past TDC");
        }
        assert!((means[0] / means[1] - 1.0).abs() < 0.03, "{means:?}");
        // Without compression it runs up to the motor line's steady speed,
        // smoothly, and fires as soon as it passes the firing speed.
        let mut flat = p.clone();
        flat.engine.compression = None;
        let (rpm, _) = crank(flat.clone(), false, 2.0, 1e-3);
        assert!(rpm[1000..].iter().all(|r| (r - rpm[1999]).abs() < 1.0), "{}", rpm[1999]);
        let (_, fired) = crank(flat, true, 1.0, 1e-3);
        assert!(fired.is_some_and(|(t, ..)| t < 0.05), "{fired:?}");
    }

    /// A stopped engine, clutch pressed (the crank free), starter off,
    /// nudged to 0.1 rpm at `angles` crank angles over the cycle: the most
    /// its kinetic energy [J] and speed [rpm] reach over `seconds`, and the
    /// most speed it is left with over the last second, worst over the
    /// angles.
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
        // The dead crank's gas forces are passive (APE-273): a cylinder's
        // charge leaks towards the air's at its volume, so a crank at rest
        // feels none, and nudged it can only lose energy. Before, the gas
        // torque faded by the speed alone, w / (w + 1 rad/s) times a full
        // charge's, and pushed along the motion expanding a charge that had
        // leaked away: nudged to 0.1 rpm (1e-5 J) it swung to 248 rpm at 1
        // kHz and 317 at 360 Hz.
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
        // Well under the Kent's ~90 N m compression peak: the compression
        // throws it back (to ~-50 rpm), and it only gets over once the
        // charge has leaked, a mean of ~40 rpm, below the 100 rpm a petrol
        // engine needs to catch, so it never does. 70 N m cranks at a mean
        // of ~200 rpm, swinging down to ~80 at each top dead centre: it
        // catches over its interval (APE-259; the check at the slowest
        // point used to keep it from catching). Before APE-273 the
        // compression faded with the crank's speed as it nearly stopped
        // near top dead centre, so 40 N m crawled over at ~7 rpm and the
        // old 60 N m estimate cranked at ~200 rpm.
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

    /// In fourth at 150 km/h on a road-held rig, H-pattern, clutch floored
    /// for long enough that the input shaft spins free.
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
        // 4 -> 3 goes in; 4 -> 1 would throw the engine to ~12 000 rpm.
        let mut rig = in_fourth_clutch_floored();
        rig.dt.set_lever(Some(3));
        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        assert!(out.gear == 3 && !out.dog_bounce && out.dog_energy < limit, "{out:?}");

        let mut rig = in_fourth_clutch_floored();
        let g = p.overall_ratio(1);
        rig.dt.set_lever(Some(1));
        let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
        assert!(out.dog_bounce && out.gear == NEUTRAL && !out.grinding && out.dog_energy > limit, "{out:?}");
        // The faces passed the impulse of an engagement at the limit,
        // momentum conserved, the speeds closer but not matched.
        let reduced = ii * ig / (ig + g * g * ii);
        assert!((out.dog_impulse + g * (2.0 * reduced * limit).sqrt()).abs() < 1e-9, "{out:?}");
        assert_eq!((rig.dt.dog_bounces(), rig.dt.last_dog()), (1, (out.dog_impulse, out.dog_energy)));
        // Lever held in first: it stays out, knocked out (APE-230).
        assert!(out.knocked_out);
        for _ in 0..200 {
            let out = rig.step(0.0, Some(1.0), [0.0; 2], 1e-3);
            assert!(out.gear == NEUTRAL && !out.dog_bounce && !out.grinding && out.dog_impulse == 0.0, "{out:?}");
            assert!(out.knocked_out && !out.dog_ratchet);
        }
        // Back to neutral and in again: it tries (and bounces) again.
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
        // Momentum about the dogs: Ig wg + G Ii wi, just before the gear
        // goes in (this step's start, nothing else acting yet).
        let momentum = |d: &Drivetrain| ig * d.gear_node_omega + g * ii * d.input_omega;
        let before = momentum(&rig.dt);
        rig.dt.gear = 1;
        let impulse = rig.dt.engage_dogs();
        assert!(impulse.bounced && (momentum(&rig.dt) - before).abs() < 1e-9 * before.abs(), "{impulse:?}");

        // Sequential: the H-pattern's 1 J limit does not apply (the
        // barrel has its own), and it goes in.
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

    /// A rig at 6300 rpm in its gear (the highest above 3500 rpm), wheels
    /// held at their speed, and the gear it is in.
    fn sequential_at_6300(p: DrivetrainParams) -> (Rig, i32) {
        let mut rig = Rig::new(p, 1e9);
        let w = 6300.0 * RPM_TO_RAD_S / rig.dt.params().overall_ratio(1);
        rig.dt.match_speed(w);
        rig.omegas = [w; 2];
        let gear = rig.dt.gear();
        (rig, gear)
    }

    /// APE-230: through a barrel the upshift is flat: the clutch carries
    /// its full capacity the step the dogs go in (the engine pulled down to
    /// the new gear through it). Without one the clutch opens and ramps
    /// back in.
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

    /// Above the barrel's limit the dogs ratchet over the faces, the cut
    /// held on, until the engine has come down far enough to go in: the
    /// shift never ends in neutral.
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

    /// A barrel downshift blips to the lower gear's speed and waits for it
    /// (up to `blip_wait`), so the dogs and the closed clutch take little.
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

    /// Firing pulses (APE-230): the gas torque about the mean adds nothing
    /// over a cycle, whatever the step; a running engine shakes at idle by
    /// them, about the same mean speed as without.
    #[test]
    fn firing_pulses_add_nothing_over_a_cycle() {
        let mut p = params();
        let c = p.engine.compression.clone().unwrap();
        for steps in [5, 7, 36, 720] {
            let sweep = CYCLE / f64::from(steps);
            let net: f64 = (0..steps).map(|i| c.firing_ripple(0.3 + f64::from(i) * sweep, sweep, 150.0, ATMOSPHERE) * sweep).sum();
            assert!(net.abs() < 1e-9 * 150.0 * CYCLE, "{steps} steps: {net} J");
        }
        // Fine steps: the gas torque peaks after a firing TDC (each pi on a
        // four), and that peak is the biggest swing.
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

    /// APE-253: the firing pulses cost no drive. Full throttle in fourth
    /// from 4000 to 6000 rpm against wheels with a car's inertia, the same
    /// time pulses on and off, at 1 kHz and 360 Hz.
    #[test]
    fn firing_pulses_cost_no_drive() {
        let (file, mass) = (CAR, 560.0);
        let car: CarParams = toml::from_str(file).unwrap();
        for h in [1e-3, 1.0 / 360.0] {
            let time = |pulses: bool| {
                let mut p = car.drivetrain();
                p.engine.compression.as_mut().unwrap().firing_pulses = pulses;
                let g = p.overall_ratio(4);
                // Each driven wheel carries half the car (radius 0.3 m).
                let mut rig = Rig::new(p, 0.5 * mass * 0.3 * 0.3);
                let w = 3800.0 * RPM_TO_RAD_S / g;
                rig.dt.match_speed(w);
                rig.dt.gear = 4;
                rig.dt.omega = w * g;
                rig.omegas = [w; 2];
                let (mut t, mut from) = (0.0, None);
                // The wheels' speed: the ECU's swings with the pulses.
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
            // 360 Hz sweeps half a firing interval a step: a few
            // tenths of a percent either way.
            let within = if h < 2e-3 { 2e-3 } else { 5e-3 };
            assert!((on / off - 1.0).abs() < within, "{h}: {on:.4} s on, {off:.4} s off");
        }
    }

    /// APE-245: the ECU's speed, the crank's mean over the last firing
    /// interval, takes the firing pulses' swing out (the limiter, idle
    /// governor and robot go by it), at 1 kHz and at 360 Hz.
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
        // Over exactly one interval, part of the oldest step counted.
        let mut s = Sweeps::new();
        for (a, t) in [(0.5, 0.01), (1.0, 0.01), (2.0, 0.01)] {
            s.push(a, t);
        }
        assert!((s.mean(2.5).unwrap() - 2.5 / 0.015).abs() < 1e-9);
        assert!((s.mean(10.0).unwrap() - 3.5 / 0.03).abs() < 1e-9, "all there is");
        assert_eq!(Sweeps::new().mean(1.0), None);
    }

    /// APE-245: the charge burns over 45 degrees from the spark rather than
    /// all at top dead centre. A Wiebe burn integrates to all of it; one
    /// bit burnt at a single volume does the polytrope's work; the
    /// pressure peaks after top dead centre, later and lower with the spark
    /// retarded; boost adds its compression.
    #[test]
    fn combustion_burns_over_the_wiebe_curve() {
        let c = params().engine.compression.unwrap();
        let n = 20_000;
        let d = BURN_ANGLE / f64::from(n);
        let integral: f64 = (0..n).map(|i| c.burn_rate(c.burn_start() + (f64::from(i) + 0.5) * d) * d).sum();
        assert!((integral - 1.0).abs() < 1e-6 && (c.burnt(c.burn_start() + BURN_ANGLE) - 1.0).abs() < 1e-12, "{integral}");
        // The quadrature against a fine sum, part way through the burn.
        let phi = 0.1;
        let fine: f64 = (0..n)
            .map(|i| c.burn_start() + (f64::from(i) + 0.5) * (phi - c.burn_start()) / f64::from(n))
            .map(|t| c.burn_rate(t) * c.volume(t).powf(POLYTROPIC - 1.0) * (phi - c.burn_start()) / f64::from(n))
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
        // [left, right] stiffness and damping.
        let each = |s: String| s.replace("stiffness = 12000.0", "stiffness = [7000.0, 5000.0]");
        assert!(parse(&each).is_ok());
        let car: crate::CarParams = toml::from_str(&each(CAR.to_owned())).unwrap();
        assert_eq!(car.drivetrain().shaft_stiffness()[2..], [7000.0, 5000.0]);
        // Lengths split a stiffness for both together only; diameters need
        // lengths; sizes positive.
        let lengths = |s: String| s.replace("[driveline]", "[driveline]\nshaft_lengths = [0.4, 0.7]");
        assert!(parse(&lengths).is_ok());
        assert!(parse(&|s| lengths(each(s))).unwrap_err().contains("shaft_lengths"));
        assert!(parse(&|s| s.replace("[driveline]", "[driveline]\nshaft_diameters = [0.03, 0.03]")).is_err());
        assert!(parse(&|s| s.replace("[driveline]", "[driveline]\nshaft_lengths = [0.4, 0.0]")).is_err());
        assert!(parse(&|s| s.replace("spider_inertia = 0.002", "spider_inertia = -0.002")).is_err());
        // Compression.
        assert!(parse(&|s| s.replace("ratio = 9.0", "ratio = 1.0")).unwrap_err().contains("compression"));
        assert!(parse(&|s| s.replace("loss = 0.3", "loss = 1.0")).is_err());
        assert!(parse(&|s| s.replace("cylinders = 4", "cylinders = 0")).is_err());
        assert!(parse(&|s| s.replace("loss = 0.3", "loss = 0.3\nfiring_order = [1, 3, 4, 2]")).is_err(), "unknown field");
        // Dogs.
        assert!(parse(&|s| s.replace("dog_bounce_energy = 80.0", "dog_bounce_energy = 0.0")).unwrap_err().contains("dog_bounce_energy"));
        assert!(parse(&|s| s.replace("ratchet_energy = 80.0", "ratchet_energy = 0.0")).unwrap_err().contains("barrel"));
        assert!(parse(&|s| s.replace("ratchet_energy = 80.0", "ratchet_energy = 80.0
blip_wait = -1.0")).unwrap_err().contains("barrel"));
    }
}
