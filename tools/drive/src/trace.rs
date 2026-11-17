//! The event trace: what the robots, the field, the contacts, the walls
//! and the marshals decided, and when, as one line per event (for `drive
//! scenario`, which writes them to `out/scenario/<name>/<seed>.trace`).
//!
//! The sink is per thread and off by default: every hook asks [`on`] (one
//! thread-local read) and does nothing more when it is off, so the
//! physics thread allocates nothing and the cars do exactly what they did
//! without it. A scenario steps its whole field inline on one thread
//! ([`start`] there, [`tick`] once a step, [`finish`] at the end); a field
//! stepped on threads of its own (`drive`, the preview) reports nothing.
//! Tracing only reads: the robots and the physics come out bit-identical
//! with it on or off (`drive lap 3` and its replay were checked byte for
//! byte).
//!
//! Each event has the simulated time, the car (its index on the contact
//! board: 0 the car in focus, 1.. the field's robots, as the robots'
//! traffic counts them) and what happened, with its reason and numbers:
//!
//! ```text
//!    52.717 c1   room                for=c0 side=left shift=2.35 to_brake=375 pressure=31.3
//! ```
//!
//! States that last (following a car, side by side, pressed, in a tow)
//! are reported as they begin and as they end (`follow` ... `follow.end
//! dur=3.21`); an end counts once the state has been gone [`DEBOUNCE`], so
//! a state flickering at its threshold does not fill the trace. Contacts
//! are episodes: from the first step two cars (or a car and a barrier)
//! touch to the first step they do not, with the impulse, peak force,
//! deepest overlap and the capsules that touched.

use apex_vehicle::contact::{Contact, Part, WallMap};
use std::cell::{Cell, RefCell};
use std::fmt;

thread_local! {
    static ON: Cell<bool> = const { Cell::new(false) };
    static SINK: RefCell<Sink> = const { RefCell::new(Sink::new()) };
}

/// Cars beyond this index (a robot alone, `usize::MAX`) keep no states.
const MAX_CAR: usize = 1 << 12;

/// A state is over once it has been gone this long [s].
pub const DEBOUNCE: f64 = 0.25;

/// Whether this thread traces (one thread-local read).
#[inline]
pub fn on() -> bool {
    ON.with(Cell::get)
}

/// Start tracing on this thread, from an empty trace at time 0.
pub fn start() {
    SINK.with_borrow_mut(|s| *s = Sink::new());
    ON.with(|o| o.set(true));
}

/// Stop tracing on this thread: the events so far (states still on and
/// contacts still touching closed now), in time order.
pub fn finish() -> Vec<Event> {
    ON.with(|o| o.set(false));
    SINK.with_borrow_mut(|s| {
        s.close_all();
        let mut events = std::mem::take(&mut s.events);
        // Ends of states are stamped when they ended (DEBOUNCE before
        // they were known): stable, so equal times keep their order.
        events.sort_by(|a, b| a.t.total_cmp(&b.t));
        *s = Sink::new();
        events
    })
}

/// The simulated time of the step about to be taken [s]; closes contact
/// episodes that did not touch in the step before.
pub fn tick(t: f64) {
    if on() {
        SINK.with_borrow_mut(|s| s.tick(t));
    }
}

/// Record `what` for car `car` now.
#[inline]
pub fn emit(car: usize, what: What) {
    if on() {
        SINK.with_borrow_mut(|s| s.push(car, what));
    }
}

/// A state that lasts, for car `car`: `now` is it this step (Some((key,
/// event)): on, the key telling one such state from another, e.g. the car
/// followed; None: off). Reported as it begins (or its key changes) and
/// as it ends.
#[inline]
pub fn level(car: usize, slot: Slot, now: Option<(u64, What)>) {
    if on() {
        SINK.with_borrow_mut(|s| s.level(car, slot, now));
    }
}

/// Car `car`'s lap timer `timer` after an update that gave `ev`: a lap
/// done, or the lap in progress invalidated.
#[inline]
pub fn timing(car: usize, timer: &apex_track::LapTimer, ev: &apex_track::TimingEvents) {
    if !on() {
        return;
    }
    if let Some(lap) = ev.lap {
        emit(car, What::Lap { n: timer.laps.len() as u32, time: lap.time, valid: lap.valid() });
    }
    if let Some(i) = ev.invalidated {
        emit(car, What::LapInvalid { s: i.s, why: i.reason.describe() });
    }
}

/// A key for [`level`] from a reason's text.
pub fn key(text: &str) -> u64 {
    text.bytes().fold(0xCBF2_9CE4_8422_2325, |h, b| (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01B3))
}

/// Cars `a` < `b` touching this step: their `contacts` (on `a`).
pub fn pair(a: usize, b: usize, contacts: &[Contact]) {
    if on() && !contacts.is_empty() {
        SINK.with_borrow_mut(|s| s.touch(a, Other::Car(b as u32), contacts, 0.0));
    }
}

/// Car `car`, at `speed` [m/s], against the barriers of `walls` this step:
/// `contacts` (on the car).
pub fn walls(car: usize, contacts: &[Contact], walls: &WallMap, speed: f64) {
    if on() && !contacts.is_empty() {
        // The deepest contact's barrier, by its numbers.
        let deepest = contacts.iter().max_by(|a, b| a.depth.total_cmp(&b.depth)).expect("not empty");
        let kind = wall_kind(walls, deepest);
        SINK.with_borrow_mut(|s| s.touch(car, Other::Barrier(kind), contacts, speed));
    }
}

/// What kind of barrier the contact `c` is with: the nearest wall to its
/// point, named from its numbers (`walls::kind_of`).
fn wall_kind(walls: &WallMap, c: &Contact) -> &'static str {
    let mut ids = Vec::new();
    walls.near(c.point, 2.0, &mut ids);
    let distance = |w: &apex_vehicle::contact::Wall| {
        let (dx, dy) = (w.b[0] - w.a[0], w.b[1] - w.a[1]);
        let len2 = dx * dx + dy * dy;
        let t = if len2 > 1e-12 { (((c.point.x - w.a[0]) * dx + (c.point.y - w.a[1]) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
        (w.a[0] + dx * t - c.point.x).hypot(w.a[1] + dy * t - c.point.y)
    };
    ids.iter()
        .map(|&i| &walls.walls[i as usize])
        .min_by(|a, b| distance(a).total_cmp(&distance(b)))
        .map_or("barrier", crate::walls::kind_of)
}

/// A state that lasts (see [`level`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Slot {
    /// Its speed capped by the car ahead in its path.
    Follow,
    /// A car alongside moves its line across.
    Alongside,
    /// A car close behind in its path (the pressure builds).
    Pressed,
    /// Pressed long enough to make room, but not making it (and why).
    RoomWait,
    /// In another car's slipstream.
    Tow,
    /// Turning round: its moves end before they begin.
    RecoverBlocked,
    /// Turning round: holding still for traffic.
    RecoverHeld,
}

impl Slot {
    const ALL: usize = 7;

    fn index(self) -> usize {
        self as usize
    }
}

/// What happened. Cars are their indices on the board (`c0`, `c1`, ...).
#[derive(Debug, Clone, PartialEq)]
pub enum What {
    /// Its speed capped by car `ahead`, `gap` [m] bumper to bumper (it
    /// keeps `keep` [m]), at `cap` [m/s] against the `want` [m/s] it would
    /// drive.
    Follow { ahead: u32, gap: f64, keep: f64, cap: f64, want: f64 },
    /// Car `other` alongside, `across` [m] (left positive): its line moved
    /// `shift` [m] away.
    Alongside { other: u32, across: f64, shift: f64 },
    /// Car `by` close behind in its path, `gap` [m] centre to centre.
    Pressed { by: u32, gap: f64 },
    /// The pressure from car `by` reached the time that makes room [s].
    PressureFull { by: u32, pressure: f64 },
    /// Pressed long enough, but no room made yet: `why`, with `value` (the
    /// distance travelled, to the braking zone, the time to wait).
    RoomWait { by: u32, why: &'static str, value: f64 },
    /// Making room for car `by`: `shift` [m] off its line, `to_brake` [m]
    /// to the next braking zone.
    Room { by: u32, shift: f64, to_brake: f64, pressure: f64 },
    /// Done making room for `by`: `why`, the car `gap` [m] ahead (centre to
    /// centre, ahead positive), after `held` [s].
    RoomEnd { by: u32, why: &'static str, gap: f64, held: f64 },
    /// Covering the inside against car `against`, `shift` [m].
    Defend { against: u32, shift: f64, to_brake: f64 },
    DefendEnd { why: &'static str },
    /// In car `ahead`'s slipstream, `gap` [m] behind it: drag at `share`.
    Tow { ahead: u32, gap: f64, share: f64 },
    /// Turning round under its own power (APE-234): `why`, facing
    /// `heading` [deg] off the lap at `speed` [m/s].
    Recover { why: &'static str, heading: f64, speed: f64 },
    /// A move done (`why`: the edge, its distance, not moving), `moved`
    /// [m]; the next one `dir` (1 forward, -1 reverse).
    RecoverMove { dir: f64, why: &'static str, moved: f64, heading: f64 },
    /// Its moves end before they begin: `why`.
    RecoverBlocked { why: &'static str, heading: f64 },
    /// Holding still for the cars near or coming.
    RecoverHeld,
    /// Turned round (within 35 deg of the lap): waiting for a gap.
    RecoverTurned { heading: f64, after: f64 },
    /// Rolled off again while waiting: turning again.
    RecoverRedo { heading: f64 },
    /// Racing again from `offset` [m] off its line, `after` [s].
    RecoverGo { offset: f64, after: f64 },
    /// Gave up turning round: on the brake for the marshal.
    RecoverGiveUp { after: f64 },
    /// The marshal will put it back once there is a gap: `why`.
    MarshalWait { why: &'static str },
    /// Put back on the track at `s` [m] after waiting `waited` [s].
    MarshalReset { s: f64, waited: f64 },
    /// Touching car `other`: its part `mine` on their `theirs`, closing at
    /// `closing` [m/s].
    Contact { other: u32, mine: Part, theirs: Part, closing: f64 },
    /// Apart again after `dur` [s]: `impulse` [N s], `peak` [N], `deepest`
    /// [m] overlap; the parts at the peak.
    ContactEnd { other: u32, dur: f64, impulse: f64, peak: f64, deepest: f64, mine: Part, theirs: Part },
    /// Into a barrier of `kind` at `speed` [m/s], closing at `closing`
    /// [m/s], `angle` [deg] off square (0 head-on), with `part`.
    Barrier { kind: &'static str, part: Part, speed: f64, closing: f64, angle: f64 },
    /// Off the barrier again after `dur` [s]; leaving at `speed` [m/s].
    BarrierEnd { kind: &'static str, dur: f64, impulse: f64, peak: f64, deepest: f64, speed: f64 },
    /// A lap done: its number, time [s], whether it counts.
    Lap { n: u32, time: f64, valid: bool },
    /// The lap in progress invalidated at `s` [m]: `why`.
    LapInvalid { s: f64, why: &'static str },
    /// Its centre `beyond` [m] past the track's edge, on the `left` or not.
    Off { left: bool, beyond: f64 },
    /// Back within the edge after `dur` [s].
    OffEnd { dur: f64 },
    /// Spinning: the velocity `slip` [deg] off the car's heading at
    /// `speed` [m/s].
    Spin { slip: f64, speed: f64 },
    /// The spin is over after `dur` [s]: caught, or `stopped`.
    SpinEnd { dur: f64, stopped: bool },
    /// It passed car `passed`, `across` [m] from it (left positive).
    Pass { passed: u32, across: f64 },
    /// The race director's news.
    Race(String),
    /// Anything else a scenario wants to mark.
    Note(String),
    /// A physical invariant broken (APE-334: `apex_vehicle::invariants`):
    /// which, and what exactly. The run ends here.
    Invariant { name: &'static str, detail: String },
    /// A state that lasts is over (see [`level`]).
    End { slot: Slot, dur: f64 },
}

/// One line of the trace.
#[derive(Debug, Clone, PartialEq)]
pub struct Event {
    /// Simulated time [s].
    pub t: f64,
    pub car: u32,
    pub what: What,
}

impl Event {
    /// The event's name, as the trace prints it ("room", "contact.end").
    pub fn name(&self) -> &'static str {
        match &self.what {
            What::Follow { .. } => "follow",
            What::Alongside { .. } => "alongside",
            What::Pressed { .. } => "pressed",
            What::PressureFull { .. } => "pressure.full",
            What::RoomWait { .. } => "room.wait",
            What::Room { .. } => "room",
            What::RoomEnd { .. } => "room.end",
            What::Defend { .. } => "defend",
            What::DefendEnd { .. } => "defend.end",
            What::Tow { .. } => "tow",
            What::Recover { .. } => "recover",
            What::RecoverMove { .. } => "recover.move",
            What::RecoverBlocked { .. } => "recover.blocked",
            What::RecoverHeld => "recover.held",
            What::RecoverTurned { .. } => "recover.turned",
            What::RecoverRedo { .. } => "recover.redo",
            What::RecoverGo { .. } => "recover.go",
            What::RecoverGiveUp { .. } => "recover.giveup",
            What::MarshalWait { .. } => "marshal.wait",
            What::MarshalReset { .. } => "marshal.reset",
            What::Contact { .. } => "contact",
            What::ContactEnd { .. } => "contact.end",
            What::Barrier { .. } => "barrier",
            What::BarrierEnd { .. } => "barrier.end",
            What::Lap { .. } => "lap",
            What::LapInvalid { .. } => "lap.invalid",
            What::Off { .. } => "off",
            What::OffEnd { .. } => "off.end",
            What::Spin { .. } => "spin",
            What::SpinEnd { .. } => "spin.end",
            What::Pass { .. } => "pass",
            What::Race(_) => "race",
            What::Note(_) => "note",
            What::Invariant { .. } => "invariant",
            What::End { slot, .. } => match slot {
                Slot::Follow => "follow.end",
                Slot::Alongside => "alongside.end",
                Slot::Pressed => "pressed.end",
                Slot::RoomWait => "room.wait.end",
                Slot::Tow => "tow.end",
                Slot::RecoverBlocked => "recover.blocked.end",
                Slot::RecoverHeld => "recover.held.end",
            },
        }
    }
}

/// A capsule's name: wheel.FL, arm.RR, nose, tub, sidepod.L.
pub fn part_name(p: Part) -> &'static str {
    const WHEELS: [&str; 4] = ["wheel.FL", "wheel.FR", "wheel.RL", "wheel.RR"];
    const ARMS: [&str; 4] = ["arm.FL", "arm.FR", "arm.RL", "arm.RR"];
    match p {
        Part::Wheel(i) => WHEELS.get(i).copied().unwrap_or("wheel"),
        Part::Arm(i) => ARMS.get(i).copied().unwrap_or("arm"),
        Part::Nose => "nose",
        Part::Tub => "tub",
        Part::Sidepod(s) if s > 0 => "sidepod.L",
        Part::Sidepod(_) => "sidepod.R",
    }
}

impl fmt::Display for Event {
    /// `   41.237 c1  room            for=c0 side=left shift=2.35 ...`
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.car == u32::MAX {
            write!(f, "{:9.3} {:<4} {:<19} ", self.t, "--", self.name())?;
        } else {
            write!(f, "{:9.3} c{:<3} {:<19} ", self.t, self.car, self.name())?;
        }
        let side = |x: f64| if x >= 0.0 { "left" } else { "right" };
        match &self.what {
            What::Follow { ahead, gap, keep, cap, want } => write!(f, "ahead=c{ahead} gap={gap:.1} keep={keep:.1} cap={cap:.1} want={want:.1}"),
            What::Alongside { other, across, shift } => write!(f, "other=c{other} on_its={} across={across:.2} shift={shift:.2}", side(*across)),
            What::Pressed { by, gap } => write!(f, "by=c{by} gap={gap:.1}"),
            What::PressureFull { by, pressure } => write!(f, "by=c{by} pressure={pressure:.1}"),
            What::RoomWait { by, why, value } => write!(f, "by=c{by} why=\"{why}\" value={value:.1}"),
            What::Room { by, shift, to_brake, pressure } => write!(f, "for=c{by} side={} shift={shift:.2} to_brake={to_brake:.0} pressure={pressure:.1}", side(*shift)),
            What::RoomEnd { by, why, gap, held } => write!(f, "for=c{by} why={why} gap={gap:.1} held={held:.2}"),
            What::Defend { against, shift, to_brake } => write!(f, "against=c{against} side={} shift={shift:.2} to_brake={to_brake:.0}", side(*shift)),
            What::DefendEnd { why } => write!(f, "why=\"{why}\""),
            What::Tow { ahead, gap, share } => write!(f, "ahead=c{ahead} gap={gap:.1} drag={share:.3}"),
            What::Recover { why, heading, speed } => write!(f, "why=\"{why}\" heading={heading:.0} speed={speed:.1}"),
            What::RecoverMove { dir, why, moved, heading } => write!(f, "ended_by=\"{why}\" moved={moved:.2} heading={heading:.0} next={}", if *dir > 0.0 { "forward" } else { "reverse" }),
            What::RecoverBlocked { why, heading } => write!(f, "why=\"{why}\" heading={heading:.0}"),
            What::RecoverHeld => write!(f, "for traffic"),
            What::RecoverTurned { heading, after } => write!(f, "heading={heading:.0} after={after:.2}"),
            What::RecoverRedo { heading } => write!(f, "heading={heading:.0}"),
            What::RecoverGo { offset, after } => write!(f, "offset={offset:.2} after={after:.2}"),
            What::RecoverGiveUp { after } => write!(f, "after={after:.2}"),
            What::MarshalWait { why } => write!(f, "why=\"{why}\""),
            What::MarshalReset { s, waited } => write!(f, "s={s:.0} waited={waited:.2}"),
            What::Contact { other, mine, theirs, closing } => write!(f, "other=c{other} parts={}/{} closing={closing:.2}", part_name(*mine), part_name(*theirs)),
            What::ContactEnd { other, dur, impulse, peak, deepest, mine, theirs } => write!(
                f,
                "other=c{other} dur={dur:.3} impulse={impulse:.1} peak_kN={:.1} deepest_mm={:.0} parts={}/{}",
                peak / 1e3,
                deepest * 1e3,
                part_name(*mine),
                part_name(*theirs)
            ),
            What::Barrier { kind, part, speed, closing, angle } => write!(f, "kind={kind} part={} speed={speed:.1} closing={closing:.1} angle={angle:.0}", part_name(*part)),
            What::BarrierEnd { kind, dur, impulse, peak, deepest, speed } => {
                write!(f, "kind={kind} dur={dur:.3} impulse={impulse:.0} peak_kN={:.1} deepest_mm={:.0} speed={speed:.1}", peak / 1e3, deepest * 1e3)
            }
            What::Lap { n, time, valid } => write!(f, "n={n} time={time:.3} valid={valid}"),
            What::LapInvalid { s, why } => write!(f, "s={s:.0} why={why}"),
            What::Off { left, beyond } => write!(f, "side={} beyond={beyond:.2}", if *left { "left" } else { "right" }),
            What::OffEnd { dur } => write!(f, "dur={dur:.2}"),
            What::Spin { slip, speed } => write!(f, "slip={slip:.0} speed={speed:.1}"),
            What::SpinEnd { dur, stopped } => write!(f, "dur={dur:.2} {}", if *stopped { "stopped" } else { "caught" }),
            What::Pass { passed, across } => write!(f, "passed=c{passed} across={across:.2}"),
            What::Race(text) | What::Note(text) => write!(f, "\"{text}\""),
            What::Invariant { name, detail } => write!(f, "{name} \"{detail}\""),
            What::End { dur, .. } => write!(f, "dur={dur:.2}"),
        }
    }
}

/// What a contact episode is with.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Other {
    Car(u32),
    Barrier(&'static str),
}

/// A contact episode while it lasts.
#[derive(Debug, Clone, Copy)]
struct Episode {
    car: u32,
    other: Other,
    since: f64,
    /// The last step it touched, and its time [s].
    last: u64,
    last_t: f64,
    impulse: f64,
    peak: f64,
    deepest: f64,
    parts: (Part, Part),
    speed: f64,
}

/// A state that lasts, per car and slot.
#[derive(Debug, Clone, Copy, Default)]
struct Level {
    on: bool,
    key: u64,
    since: f64,
    /// Gone since [s] (not yet [`DEBOUNCE`]).
    gone: Option<f64>,
}

#[derive(Debug)]
struct Sink {
    t: f64,
    dt: f64,
    step: u64,
    events: Vec<Event>,
    levels: Vec<[Level; Slot::ALL]>,
    episodes: Vec<Episode>,
}

impl Sink {
    const fn new() -> Self {
        Self { t: 0.0, dt: 1e-3, step: 0, events: Vec::new(), levels: Vec::new(), episodes: Vec::new() }
    }

    fn push(&mut self, car: usize, what: What) {
        self.events.push(Event { t: self.t, car: car as u32, what });
    }

    fn tick(&mut self, t: f64) {
        if t > self.t {
            self.dt = t - self.t;
        }
        self.t = t;
        self.step += 1;
        // Episodes that did not touch in the step just taken are over.
        let step = self.step;
        let mut k = 0;
        while k < self.episodes.len() {
            if self.episodes[k].last + 1 < step {
                let e = self.episodes.swap_remove(k);
                self.end_episode(e);
            } else {
                k += 1;
            }
        }
        // States gone long enough are over.
        for car in 0..self.levels.len() {
            for slot in 0..Slot::ALL {
                let l = self.levels[car][slot];
                if let (true, Some(gone)) = (l.on, l.gone)
                    && t - gone >= DEBOUNCE
                {
                    self.levels[car][slot] = Level::default();
                    self.events.push(Event { t: gone, car: car as u32, what: What::End { slot: SLOTS[slot], dur: gone - l.since } });
                }
            }
        }
    }

    fn level(&mut self, car: usize, slot: Slot, now: Option<(u64, What)>) {
        // A robot driving alone (no traffic) has no index.
        if car > MAX_CAR {
            return;
        }
        if self.levels.len() <= car {
            self.levels.resize(car + 1, [Level::default(); Slot::ALL]);
        }
        let t = self.t;
        let l = &mut self.levels[car][slot.index()];
        match now {
            Some((key, what)) => {
                let begin = !l.on || l.key != key;
                if begin {
                    *l = Level { on: true, key, since: t, gone: None };
                    self.push(car, what);
                } else {
                    l.gone = None;
                }
            }
            None => {
                if l.on && l.gone.is_none() {
                    l.gone = Some(t);
                }
            }
        }
    }

    fn touch(&mut self, car: usize, other: Other, contacts: &[Contact], speed: f64) {
        let car = car as u32;
        let push: f64 = contacts.iter().map(|c| c.force_on_a.dot(c.normal).max(0.0)).sum();
        let deepest = contacts.iter().max_by(|a, b| a.depth.total_cmp(&b.depth)).expect("not empty");
        let (t, step, dt) = (self.t, self.step, self.dt);
        if let Some(e) = self.episodes.iter_mut().find(|e| e.car == car && e.other == other) {
            e.last = step;
            e.last_t = t;
            e.impulse += push * dt;
            if push > e.peak {
                e.peak = push;
                e.parts = (deepest.part_a, deepest.part_b);
            }
            e.deepest = e.deepest.max(deepest.depth);
            e.speed = speed;
            return;
        }
        let closing = contacts.iter().map(|c| c.closing_speed).fold(f64::NEG_INFINITY, f64::max);
        self.episodes.push(Episode { car, other, since: t, last: step, last_t: t, impulse: push * dt, peak: push, deepest: deepest.depth, parts: (deepest.part_a, deepest.part_b), speed });
        let what = match other {
            Other::Car(b) => What::Contact { other: b, mine: deepest.part_a, theirs: deepest.part_b, closing },
            Other::Barrier(kind) => {
                // Off square: the angle between the push and straight back
                // along the car's way in (0: head-on).
                let angle = if speed > 0.1 { (closing / speed).clamp(-1.0, 1.0).acos().to_degrees() } else { 90.0 };
                What::Barrier { kind, part: deepest.part_a, speed, closing, angle }
            }
        };
        self.push(car as usize, what);
    }

    fn end_episode(&mut self, e: Episode) {
        // It ended in the step after its last touch.
        let end = e.last_t + self.dt;
        let dur = end - e.since;
        let what = match e.other {
            Other::Car(b) => What::ContactEnd { other: b, dur, impulse: e.impulse, peak: e.peak, deepest: e.deepest, mine: e.parts.0, theirs: e.parts.1 },
            Other::Barrier(kind) => What::BarrierEnd { kind, dur, impulse: e.impulse, peak: e.peak, deepest: e.deepest, speed: e.speed },
        };
        self.events.push(Event { t: end, car: e.car, what });
    }

    fn close_all(&mut self) {
        for e in std::mem::take(&mut self.episodes) {
            self.end_episode(e);
        }
        let t = self.t;
        for car in 0..self.levels.len() {
            for slot in 0..Slot::ALL {
                let l = self.levels[car][slot];
                if l.on {
                    let end = l.gone.unwrap_or(t);
                    self.events.push(Event { t: end, car: car as u32, what: What::End { slot: SLOTS[slot], dur: end - l.since } });
                }
            }
        }
        self.levels.clear();
    }
}

const SLOTS: [Slot; Slot::ALL] = [Slot::Follow, Slot::Alongside, Slot::Pressed, Slot::RoomWait, Slot::Tow, Slot::RecoverBlocked, Slot::RecoverHeld];

#[cfg(test)]
mod tests {
    use super::*;
    use apex_core::math::Vec3;

    fn contact(force: f64) -> Contact {
        Contact { point: Vec3::ZERO, normal: Vec3::X, depth: 0.01, force_on_a: Vec3::X * force, part_a: Part::Wheel(1), part_b: Part::Sidepod(1), closing_speed: 2.0 }
    }

    /// Off, nothing is kept; on, states report their begin and (debounced)
    /// end, contact episodes their begin and end with the impulse, and the
    /// trace comes back in time order.
    #[test]
    fn states_and_episodes_begin_and_end() {
        emit(0, What::Note("not traced".into()));
        start();
        let mut t = 0.0;
        for k in 0..2000 {
            t = f64::from(k) * 1e-3;
            tick(t);
            // Following from 0.1 s to 0.5 s, with one step's flicker.
            let following = (100..500).contains(&k) && k != 300;
            level(1, Slot::Follow, following.then_some((2, What::Follow { ahead: 2, gap: 5.0, keep: 3.0, cap: 30.0, want: 35.0 })));
            // Touching from 1.0 s for 10 steps at 1 kN.
            if (1000..1010).contains(&k) {
                pair(1, 2, &[contact(1000.0)]);
            }
        }
        let events = finish();
        assert!(!on());
        let names: Vec<&str> = events.iter().map(Event::name).collect();
        assert_eq!(names, ["follow", "follow.end", "contact", "contact.end"], "{events:#?}");
        assert!((events[1].t - 0.5).abs() < 1e-9 && matches!(events[1].what, What::End { dur, .. } if (dur - 0.4).abs() < 1e-9));
        match events[3].what {
            What::ContactEnd { impulse, dur, peak, .. } => {
                assert!((impulse - 10.0).abs() < 1e-6 && (dur - 0.01).abs() < 1e-9 && peak == 1000.0, "{:?}", events[3]);
            }
            ref w => panic!("{w:?}"),
        }
        assert!(t > 1.9);
        assert!(events.windows(2).all(|w| w[0].t <= w[1].t));
        println!("{}", events.iter().map(|e| e.to_string()).collect::<Vec<_>>().join("\n"));
    }
}
