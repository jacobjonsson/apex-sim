//! The other cars on the track (APE-24): robot drivers in cars of their
//! own, stepped on the physics thread with the player's car (or, in the
//! preview and `drive lap`, the robot the camera follows), each with its
//! own controls, tires and lap timer.
//!
//! The car in focus stays outside the field: its inputs, force feedback,
//! sound, replay and HUD are its own, as they were with one car. In `drive`
//! and the preview the field steps on a thread of its own
//! ([`FieldThread`]), up to the step the physics thread has reached: on the
//! physics thread, 11 robots' ~240 us a step moved the force feedback's
//! set_torque -> write p99 from 2.2 to 2.9-3.4 ms (over its 3 ms target);
//! the same load on another thread left it at 2.2 ms. A thread takes up to
//! [`ROBOTS_PER_THREAD`] robots (~22 us each a step), so a big field keeps
//! up with real time on several. The robots do not depend on the car in
//! focus, so they come out the same however the threads are timed. `drive
//! lap` and `preview --repeatable` step them inline.
//!
//! The cars start from the track's grid (`Track::grid_slot`), the car in
//! focus in its own slot. They touch each other and the car in focus
//! (APE-28, [`board`]): each step's contacts come from every car's state
//! after the step before, so the threads agree and a replay plays them
//! again to the bit. Each robot sees the others from the same states
//! (APE-32, `autopilot::Traffic`): it follows the car ahead in its path and
//! keeps clear of one alongside. All of them share one racing line and
//! speed profile (planned once, `autopilot::Plan`).

pub mod board;
pub mod marshal;
#[cfg(test)]
pub mod pack;

use crate::autopilot::{Autopilot, Driver, Traffic};
use crate::race::{Director, RaceSetup};
use board::{Board, FocusContact, Touch};
use apex_vehicle::CarDefinition;
use apex_vehicle::contact::{BodyState, Contact, ContactParams, ContactShape, WallMap};
use crate::laps::wheel_contacts;
use crate::scene::Snapshot;
use crate::sound;
use apex_audio::OtherCar;
use apex_track::{LapTimer, Track};
use apex_vehicle::{Car, CarOutput, Controls};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

/// A robot in the field.
#[derive(Debug)]
pub struct Rival {
    /// Race number.
    pub number: u32,
    /// Grid slot it started from (0 = pole).
    pub slot: usize,
    pub car: Car,
    pub pilot: Autopilot,
    /// The last step's output and controls.
    pub out: CarOutput,
    pub controls: Controls,
    pub timer: LapTimer,
    /// The contacts on it in the last step.
    pub contacts: Vec<Contact>,
    /// Over the session: steps in contact, the deepest overlap [m] and the
    /// hardest single contact [N].
    pub touched: u64,
    pub deepest: f64,
    pub hardest: f64,
    /// Running total of its contact impulse [N s] (its crashes' sound).
    pub impacts: f64,
    /// Gets it going again after a spin or an off (APE-36).
    pub marshal: marshal::Marshal,
    /// As last handed to the renderer (the wheels' spin carries on from it).
    snapshot: Snapshot,
}

/// The robots on the track besides the car in focus.
#[derive(Debug, Default)]
pub struct Field {
    pub rivals: Vec<Rival>,
    /// Simulated time [s], from the first step.
    time: f64,
    /// Wall time of each step of the whole field: a count per whole
    /// microsecond, the last bucket [`TIMED_US`] and over (no allocation on
    /// the physics thread).
    step_us: Vec<u64>,
    /// Steps taken.
    steps: u64,
    /// Contact with the others, through the board.
    contact: Option<FieldContact>,
    /// A race (APE-37), and the car in focus's number in it.
    pub race: Option<RaceSetup>,
    pub focus_number: u32,
}

/// A field's side of the [`Board`]: its robots are cars `first..` on it.
#[derive(Debug, Clone)]
struct FieldContact {
    board: Arc<Board>,
    first: usize,
    touch: Touch,
    states: Vec<BodyState>,
    /// Every car on the track, for the robots' eyes.
    traffic: Vec<Traffic>,
    hints: Vec<Option<usize>>,
    ids: Vec<u32>,
    /// The race, as this field sees it (every field thread and the car in
    /// focus run one each, from the same traffic: they agree).
    race: Option<Director>,
}

/// The contacts of the car in focus `focus` (a `def` like the robots'):
/// with `walls`, and, when `field` has robots, with them through a new
/// board they share (the field is attached to it).
pub fn touching(focus: &Car, field: &mut Field, def: &CarDefinition, track: &Arc<Track>, walls: Option<Arc<WallMap>>) -> FocusContact {
    touching_with(focus, field, def, track, walls, ContactParams::default())
}

/// [`touching`] with contact constants `params` (`drive scenario --set
/// contact.stiffness=...`).
pub fn touching_with(focus: &Car, field: &mut Field, def: &CarDefinition, track: &Arc<Track>, walls: Option<Arc<WallMap>>, params: ContactParams) -> FocusContact {
    let touch = Touch { shape: Arc::new(ContactShape::new(def)), params, walls };
    let mut numbers = vec![field.focus_number];
    numbers.extend(field.rivals.iter().map(|r| r.number));
    let widths = Arc::new(track.stations().iter().map(|s| s.half_width).collect::<Vec<_>>());
    let race = field.race.map(|setup| Director::new(setup, track.length(), &numbers, STEP).with_limits(widths));
    if field.is_empty() {
        return FocusContact::new(None, touch, Arc::clone(track)).racing(race);
    }
    let mut states = vec![BodyState::of(focus)];
    states.extend(field.rivals.iter().map(|r| BodyState::of(&r.car)));
    let board = Arc::new(Board::new(states));
    field.contact = Some(FieldContact { board: Arc::clone(&board), first: 1, touch: touch.clone(), states: Vec::new(), traffic: Vec::new(), hints: Vec::new(), ids: Vec::new(), race: race.clone() });
    FocusContact::new(Some(board), touch, Arc::clone(track)).racing(race)
}

/// The physics step a race is timed in [s] (the cars' 1 kHz).
pub const STEP: f64 = 1e-3;

/// [`Field::step`]'s timing histogram runs to this many microseconds.
const TIMED_US: usize = 5000;

/// Robots a field thread steps: ~270 us a step at ~22 us a robot, a
/// quarter of the 1 ms step, so a thread keeps up even at its p99.
pub const ROBOTS_PER_THREAD: usize = 12;

/// Grid slots of an `n`-car field: the focus car's, and the others'.
/// `Focus::Back` puts the focus car last (the player chasing the field),
/// `Middle` mid-grid (cars ahead and behind in view: the preview and the
/// bench), `Pole` first.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Focus {
    Pole,
    Middle,
    Back,
}

impl Focus {
    /// The focus car's slot in an `n`-car field.
    pub fn slot(self, n: usize) -> usize {
        match self {
            Self::Pole => 0,
            Self::Middle => n / 2,
            Self::Back => n.saturating_sub(1),
        }
    }
}

impl Field {
    /// Robots in every slot of an `n`-car grid but `focus`'s, each in a
    /// car from `new_car` placed in its slot, driven by a copy of `pilot`
    /// (sharing its plan). Empty for `n` < 2. Every robot is the same
    /// driver; [`Self::with_drivers`] makes them each their own.
    pub fn new(track: &Track, n: usize, focus: usize, new_car: impl Fn() -> Car, pilot: &Autopilot) -> Self {
        let rivals = (0..n)
            .filter(|&k| k != focus)
            .map(|slot| {
                let mut car = new_car();
                let (x, y, yaw) = track.grid_slot(slot);
                car.place(x, y, yaw);
                let mut pilot = pilot.clone();
                pilot.reset();
                Rival {
                    number: slot as u32 + 1,
                    slot,
                    car,
                    pilot,
                    out: CarOutput::default(),
                    controls: Controls::default(),
                    timer: LapTimer::new(),
                    contacts: Vec::new(),
                    touched: 0,
                    deepest: 0.0,
                    hardest: 0.0,
                    impacts: 0.0,
                    marshal: marshal::Marshal::default(),
                    snapshot: Snapshot { number: slot as u32 + 1, ..Snapshot::default() },
                }
            })
            .collect();
        Self { rivals, time: 0.0, step_us: vec![0; TIMED_US + 1], steps: 0, contact: None, race: None, focus_number: focus as u32 + 1 }
    }

    /// Car numbers from `grid` (the number in each slot; APE-39) instead
    /// of slot + 1 (before [`Self::with_drivers`]: a driver goes with the
    /// number).
    pub fn numbered(mut self, grid: Option<&[u32]>) -> Self {
        if let Some(g) = grid {
            for r in &mut self.rivals {
                if let Some(&n) = g.get(r.slot) {
                    r.number = n;
                    r.snapshot.number = n;
                }
            }
        }
        self
    }

    /// The field races `setup` (None: free running), the car in focus
    /// being number `focus_number` (before [`touching`]).
    pub fn racing(mut self, setup: Option<RaceSetup>, focus_number: u32) -> Self {
        self.race = setup;
        self.focus_number = focus_number;
        self
    }

    /// Each robot its own driver (APE-34, `Driver::of` its number): its
    /// share of the field's `pace` [g] (the speeds planned again on
    /// `pilot`'s line, for the car `def`), its wander, gap and mistakes.
    pub fn with_drivers(mut self, pilot: &Autopilot, def: &CarDefinition, pace: f64) -> Self {
        let Some(plan) = pilot.plan() else { return self };
        for r in &mut self.rivals {
            let driver = Driver::of(r.number);
            let mut p = Autopilot::with_plan(Arc::new(plan.repaced(def, pace * driver.pace)));
            p.driver = driver;
            r.pilot = p;
        }
        self
    }

    pub fn len(&self) -> usize {
        self.rivals.len()
    }

    pub fn is_empty(&self) -> bool {
        self.rivals.is_empty()
    }

    /// The field in parts of at most `n` robots, in order, each from the
    /// same time (their timings start afresh).
    fn split(self, n: usize) -> Vec<Field> {
        let (time, steps) = (self.time, self.steps);
        let mut rivals = self.rivals.into_iter().peekable();
        let mut parts = Vec::new();
        let mut first = 0;
        while rivals.peek().is_some() {
            let part: Vec<Rival> = rivals.by_ref().take(n.max(1)).collect();
            // Each part's robots keep their places on the board.
            let contact = self.contact.as_ref().map(|c| FieldContact { first: c.first + first, ..c.clone() });
            first += part.len();
            parts.push(Field { rivals: part, time, step_us: vec![0; TIMED_US + 1], steps, contact, race: self.race, focus_number: self.focus_number });
        }
        parts
    }

    /// One physics step of `dt` for every robot: its controls from its
    /// last state, the step, its lap timer.
    pub fn step(&mut self, track: &Track, dt: f64) {
        if self.rivals.is_empty() {
            return;
        }
        apex_core::profile_scope!("field step");
        let start = Instant::now();
        self.time += dt;
        // Contacts from every car's state after the last step.
        if let Some(c) = &mut self.contact {
            let read = c.board.read(self.steps, &mut c.states);
            if read {
                Traffic::locate_all(track, &c.states, &mut c.hints, &mut c.traffic);
            } else {
                c.traffic.clear();
            }
            if let Some(race) = &mut c.race {
                race.step(&c.traffic);
                for (i, r) in self.rivals.iter_mut().enumerate() {
                    race.drive(c.first + i, &mut r.pilot);
                }
            }
            for (i, r) in self.rivals.iter_mut().enumerate() {
                if read {
                    r.contacts.clear();
                    c.touch.on(c.first + i, &c.states, &mut r.contacts);
                    let cars = r.contacts.len();
                    c.touch.walls(&c.states[c.first + i], &mut c.ids, &mut r.contacts);
                    c.touch.trace_walls(c.first + i, &c.states[c.first + i], &r.contacts[cars..]);
                    c.touch.apply(&mut r.car, &r.contacts);
                    if !r.contacts.is_empty() {
                        r.touched += 1;
                        for k in &r.contacts {
                            r.deepest = r.deepest.max(k.depth);
                            r.hardest = r.hardest.max(k.force_on_a.length());
                            r.impacts += k.force_on_a.dot(k.normal).max(0.0) * dt;
                        }
                    }
                } else {
                    r.contacts.clear();
                }
            }
        }
        self.steps += 1;
        let (traffic, first) = self.contact.as_ref().map_or((&[][..], 0), |c| (c.traffic.as_slice(), c.first));
        for (i, r) in self.rivals.iter_mut().enumerate() {
            // Stuck, beached or spun round: back on the track in a gap.
            if let Some(here) = traffic.get(first + i)
                && let Some((x, y, yaw)) = r.marshal.step(track, &r.car, here, traffic, first + i, r.pilot.self_help(), dt)
            {
                r.car.place(x, y, yaw);
                r.pilot.reset();
            }
            r.controls = r.pilot.controls_in_traffic(track, &mut r.car, &r.out, traffic, first + i, dt);
            r.car.set_drag_share(crate::autopilot::drag_share(traffic, first + i, track.length()));
            crate::autopilot::trace_tow(traffic, first + i, track.length());
            r.out = r.car.step(&r.controls, dt);
            let timing = r.timer.update(track, r.car.position, Some(&wheel_contacts(&r.car, &r.out)), self.time);
            crate::trace::timing(first + i, &r.timer, &timing);
        }
        if let Some(c) = &mut self.contact {
            c.states.clear();
            c.states.extend(self.rivals.iter().map(|r| BodyState::of(&r.car)));
            c.board.publish(c.first, self.steps, &c.states);
        }
        let us = start.elapsed().as_micros().min(TIMED_US as u128) as usize;
        self.step_us[us] += 1;
    }

    /// Every robot's state digest (`Car::state_digest`) folded in order
    /// into `h`, for a replay to prove the field ended where it did.
    pub fn fold_digest(&self, h: u64) -> u64 {
        self.rivals.iter().fold(h, |h, r| (h ^ r.car.state_digest()).wrapping_mul(0x0000_0100_0000_01B3))
    }

    /// The race as this field sees it (None: no race, or not touching).
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn race(&self) -> Option<&Director> {
        self.contact.as_ref()?.race.as_ref()
    }

    /// [`Self::fold_digest`] from the start.
    pub fn digest(&self) -> u64 {
        self.fold_digest(0xCBF2_9CE4_8422_2325)
    }

    /// How the robots came through: "11 robots: 11 upright, fastest 52
    /// m/s; 4 touched another car, deepest overlap 12 mm, hardest 9.1 kN".
    pub fn health(&self) -> String {
        let upright = self.rivals.iter().filter(|r| r.car.orientation.rotate(apex_core::math::Vec3::Z).z > 0.5).count();
        let fastest = self.rivals.iter().map(|r| r.car.velocity.length()).fold(0.0, f64::max);
        let finite = self.rivals.iter().all(|r| r.car.position.x.is_finite() && r.car.velocity.x.is_finite());
        let touched = self.rivals.iter().filter(|r| r.touched > 0).count();
        let deepest = self.rivals.iter().map(|r| r.deepest).fold(0.0, f64::max);
        let hardest = self.rivals.iter().map(|r| r.hardest).fold(0.0, f64::max);
        format!(
            "{} robots: {upright} upright, fastest now {fastest:.0} m/s{}; {touched} touched another car, deepest overlap {:.0} mm, hardest {:.1} kN",
            self.rivals.len(),
            if finite { "" } else { ", NOT FINITE" },
            deepest * 1e3,
            hardest / 1e3
        )
    }

    /// The field's wall time per physics step: "11 robots: 230 us per step
    /// at p50 (21 us a car), p99 260 us, max 410 us". None before a step.
    pub fn timing(&self) -> Option<String> {
        let steps: u64 = self.step_us.iter().sum();
        if steps == 0 || self.rivals.is_empty() {
            return None;
        }
        // The microsecond bucket holding quantile p.
        let q = |p: f64| {
            let want = (p * steps as f64).ceil().max(1.0) as u64;
            let mut seen = 0;
            self.step_us.iter().position(|&c| {
                seen += c;
                seen >= want
            })
        };
        let at = |p: f64| q(p).map_or("?".into(), |us| if us >= TIMED_US { format!(">={TIMED_US}") } else { us.to_string() });
        let p50 = q(0.5).unwrap_or(0) as f64;
        Some(format!(
            "{} robots: {} us per step at p50 ({:.1} us a car), p99 {} us, max {} us over {steps} steps",
            self.rivals.len(),
            at(0.5),
            p50 / self.rivals.len() as f64,
            at(0.99),
            at(1.0),
        ))
    }

    /// The robots as the other cars' sound hears them, into `out`
    /// (cleared first).
    pub fn sounds(&self, out: &mut Vec<OtherCar>) {
        out.clear();
        for r in &self.rivals {
            out.push(sound::other_car(&r.car, &r.out, &r.controls, sound::peak_torque(&r.car), r.impacts));
        }
    }

    /// The robots as the renderer draws them, into `out` (cleared first).
    pub fn snapshots(&mut self, out: &mut Vec<Snapshot>) {
        out.clear();
        for r in &mut self.rivals {
            r.snapshot = Snapshot::of(&r.car, &r.out, &r.controls, self.time, &r.snapshot);
            out.push(r.snapshot);
        }
    }
}

/// A [`Field`] stepped on its own thread ("field", normal priority), up
/// to the step count the physics thread hands it ([`Self::advance_to`]).
/// It publishes the cars' snapshots and sound each time it has caught up.
/// The physics thread never waits for it.
#[derive(Debug)]
pub struct FieldThread {
    sync: Arc<FieldSync>,
    handle: Option<JoinHandle<Field>>,
}

#[derive(Debug, Default)]
struct FieldSync {
    /// Steps the car in focus has done.
    target: AtomicU64,
    stop: AtomicBool,
}

impl FieldThread {
    /// Start stepping `field` on `track` by `dt`; `publish` gets the
    /// snapshots whenever the field has caught up.
    pub fn start(mut field: Field, track: Arc<Track>, dt: f64, publish: impl Fn(&[Snapshot], &[OtherCar]) + Send + 'static) -> std::io::Result<Self> {
        let robots = field.len();
        let sync = Arc::new(FieldSync::default());
        let s = Arc::clone(&sync);
        let handle = thread::Builder::new().name(format!("field ({robots} robots)")).spawn(move || {
            apex_core::profile::thread_name("field");
            let mut done = 0u64;
            let mut shots = Vec::with_capacity(field.len());
            let mut sounds = Vec::with_capacity(field.len());
            loop {
                let target = s.target.load(Ordering::Acquire);
                if done < target {
                    while done < target {
                        field.step(&track, dt);
                        done += 1;
                    }
                    field.snapshots(&mut shots);
                    field.sounds(&mut sounds);
                    publish(&shots, &sounds);
                    continue;
                }
                // Stopped only once caught up with the last target.
                if s.stop.load(Ordering::Acquire) {
                    break field;
                }
                thread::park_timeout(Duration::from_millis(5));
            }
        })?;
        Ok(Self { sync, handle: Some(handle) })
    }

    /// The car in focus has done `steps` steps: the field catches up.
    pub fn advance_to(&self, steps: u64) {
        self.sync.target.store(steps, Ordering::Release);
        if let Some(h) = &self.handle {
            h.thread().unpark();
        }
    }

    /// Catch up with the last [`Self::advance_to`], then stop; the field
    /// (None if its thread panicked).
    pub fn stop(mut self) -> Option<Field> {
        self.sync.stop.store(true, Ordering::Release);
        let h = self.handle.take()?;
        h.thread().unpark();
        h.join().ok()
    }
}

impl Drop for FieldThread {
    fn drop(&mut self) {
        self.sync.stop.store(true, Ordering::Release);
        if let Some(h) = self.handle.take() {
            h.thread().unpark();
            let _ = h.join();
        }
    }
}

/// Where the field steps: on the physics thread (`drive lap`, and the
/// preview under `--repeatable`, whose frames must not depend on thread
/// timing) or on threads of its own.
#[derive(Debug)]
pub enum Stepper {
    Inline(Box<Field>),
    Threads(Vec<FieldThread>),
}

impl Stepper {
    /// `field` on threads of its own, [`ROBOTS_PER_THREAD`] robots each,
    /// unless `inline` (or it is empty). `publish(first, cars, sounds)`: a
    /// thread's cars, `first` the index of its first in the field.
    pub fn new(field: Field, track: Option<&Arc<Track>>, dt: f64, inline: bool, publish: impl Fn(usize, &[Snapshot], &[OtherCar]) + Clone + Send + 'static) -> std::io::Result<Self> {
        match track {
            Some(track) if !inline && !field.is_empty() => {
                let mut threads = Vec::new();
                let mut first = 0;
                for part in field.split(ROBOTS_PER_THREAD) {
                    let (at, publish) = (first, publish.clone());
                    first += part.len();
                    threads.push(FieldThread::start(part, track.clone(), dt, move |s, a| publish(at, s, a))?);
                }
                Ok(Self::Threads(threads))
            }
            _ => Ok(Self::Inline(Box::new(field))),
        }
    }

    /// The car in focus has just done step number `steps`: an inline
    /// field steps once, a threaded one is told.
    pub fn stepped(&mut self, track: &Track, steps: u64, dt: f64) {
        match self {
            Self::Inline(f) => f.step(track, dt),
            Self::Threads(t) => t.iter().for_each(|t| t.advance_to(steps)),
        }
    }

    /// An inline field's snapshots and sounds, into `out` and `sounds` (a
    /// threaded field publishes its own); false if there is nothing to
    /// publish.
    pub fn snapshots(&mut self, out: &mut Vec<Snapshot>, sounds: &mut Vec<OtherCar>) -> bool {
        match self {
            Self::Inline(f) if !f.is_empty() => {
                f.snapshots(out);
                f.sounds(sounds);
                true
            }
            _ => false,
        }
    }

    /// Stop stepping (a thread catches up first): what the field leaves.
    pub fn finish(self) -> Finished {
        let line = |f: &Field| f.timing().map(|t| format!("{t}
       {}", f.health()));
        let best = |f: &Field| f.rivals.iter().filter_map(|r| r.timer.best()).reduce(f64::min);
        match self {
            Self::Inline(f) => Finished { timing: line(&f), digest: (!f.is_empty()).then(|| f.digest()), best: best(&f) },
            Self::Threads(t) => {
                let parts: Vec<Option<Field>> = t.into_iter().map(FieldThread::stop).collect();
                let lines: Vec<String> = parts.iter().flatten().filter_map(line).collect();
                let digest = parts.iter().try_fold(0xCBF2_9CE4_8422_2325, |h, p| p.as_ref().map(|f| f.fold_digest(h)));
                let best = parts.iter().flatten().filter_map(best).reduce(f64::min);
                Finished { timing: (!lines.is_empty()).then(|| lines.join("; ")), digest, best }
            }
        }
    }
}

/// Positions in a race (APE-33): every car's progress round the laps, the
/// passes between them (two cars within 20 m swapping places), and whether
/// each was clean (neither car touched anything within 1.5 s of it).
#[derive(Debug, Default)]
pub struct RaceWatch {
    /// Per car (0 the car in focus, then the robots): distance covered
    /// [m], where on the lap it was, its hint; when it touched [s].
    progress: Vec<f64>,
    last_s: Vec<f64>,
    hints: Vec<Option<usize>>,
    touched: Vec<Vec<f64>>,
    /// (time [s], car, car) of each pass, the first now ahead.
    passes: Vec<(f64, usize, usize)>,
    started: bool,
}

/// Cars this close [m] swapping places is a pass (not a lapping glitch);
/// a touch this near a pass in time [s] makes it unclean.
const PASS_NEAR: f64 = 20.0;
const CLEAN_WINDOW: f64 = 1.5;

impl RaceWatch {
    /// One step at time `t`: the car in focus (and whether it touched
    /// anything), the field.
    pub fn update(&mut self, track: &Track, t: f64, focus: &Car, focus_touched: bool, field: &Field) {
        let n = 1 + field.len();
        let len = track.length();
        if !self.started {
            self.progress = vec![0.0; n];
            self.last_s = vec![f64::NAN; n];
            self.hints = vec![None; n];
            self.touched = vec![Vec::new(); n];
        }
        let before = self.progress.clone();
        let cars = std::iter::once((focus, focus_touched)).chain(field.rivals.iter().map(|r| (&r.car, !r.contacts.is_empty())));
        for (k, (car, touched)) in cars.enumerate() {
            let loc = track.locate(car.position, self.hints[k]);
            self.hints[k] = Some(loc.index);
            if self.last_s[k].is_nan() {
                // From the grid: behind the line, so the lap starts there.
                self.progress[k] = loc.s - if loc.s > 0.5 * len { len } else { 0.0 };
            } else {
                let d = (loc.s - self.last_s[k] + 0.5 * len).rem_euclid(len) - 0.5 * len;
                self.progress[k] += d;
            }
            self.last_s[k] = loc.s;
            if touched {
                self.touched[k].push(t);
            }
        }
        if !self.started {
            self.started = true;
            return;
        }
        for i in 0..n {
            for j in 0..n {
                let (was, now) = (before[i] - before[j], self.progress[i] - self.progress[j]);
                if i != j && was < 0.0 && now >= 0.0 && now.abs() < PASS_NEAR {
                    self.passes.push((t, i, j));
                }
            }
        }
    }

    /// The passes, how many were clean, how many the robots tried and gave
    /// up, and the order now.
    pub fn summary(&self, field: &Field) -> String {
        let near = |car: usize, t: f64| self.touched[car].iter().any(|&x| (x - t).abs() < CLEAN_WINDOW);
        let clean = self.passes.iter().filter(|&&(t, i, j)| !near(i, t) && !near(j, t)).count();
        let made_room: u32 = field.rivals.iter().map(|r| r.pilot.made_room).sum();
        let mut order: Vec<usize> = (0..self.progress.len()).collect();
        order.sort_by(|&a, &b| self.progress[b].total_cmp(&self.progress[a]));
        let number = |k: usize| if k == 0 { "focus".to_string() } else { format!("#{}", field.rivals[k - 1].number) };
        format!(
            "passes: {} ({clean} clean: no touch within {CLEAN_WINDOW} s); the robots made room {made_room} times; order now: {}",
            self.passes.len(),
            order.iter().map(|&k| number(k)).collect::<Vec<_>>().join(" ")
        )
    }
}

/// What a field leaves when it stops: its timing and health (a line per
/// thread), its digest (None if a thread was lost), its best valid lap.
#[derive(Debug, Clone, Default)]
pub struct Finished {
    pub timing: Option<String>,
    pub digest: Option<u64>,
    pub best: Option<f64>,
}

#[cfg(test)]
mod tests {
    use super::*;
    use apex_track::TrackLibrary;
    use apex_vehicle::{CarDefinition, Controls};
    use std::path::Path;
    use std::sync::Arc;

    fn data() -> std::path::PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    fn track(id: &str) -> Arc<Track> {
        let lib = TrackLibrary::load(&data()).unwrap();
        let entry = lib.tracks.iter().find(|t| t.id == id).unwrap();
        Arc::new(Track::load(&data(), &entry.file).unwrap())
    }

    #[test]
    fn a_field_splits_in_order_into_parts_of_at_most_n() {
        let track = track("zandvoort");
        let def = CarDefinition::load(&data(), "cars/ff1600_placeholder.toml").unwrap();
        let pilot = Autopilot::racing(&track, &def, Autopilot::RACING_PACE);
        let field = Field::new(&track, 30, 4, || Car::new(def.clone()), &pilot);
        let numbers: Vec<u32> = field.rivals.iter().map(|r| r.number).collect();
        let parts = field.split(ROBOTS_PER_THREAD);
        assert_eq!(parts.iter().map(Field::len).collect::<Vec<_>>(), vec![12, 12, 5]);
        assert_eq!(parts.iter().flat_map(|p| p.rivals.iter().map(|r| r.number)).collect::<Vec<_>>(), numbers);
    }

    #[test]
    fn focus_slots() {
        assert_eq!(Focus::Pole.slot(12), 0);
        assert_eq!(Focus::Middle.slot(12), 6);
        assert_eq!(Focus::Back.slot(12), 11);
        assert_eq!(Focus::Back.slot(1), 0);
    }

    /// Eleven robots from the grid round Zandvoort for 20 s: each on its
    /// own slot to start with, all of them away and lapping (no car
    /// stopped or off the track), every one moving on its own.
    #[test]
    fn a_field_of_robots_drives_off_the_grid() {
        let track = track("zandvoort");
        let def = CarDefinition::load(&data(), "cars/ff1600_placeholder.toml").unwrap();
        let new_car = || {
            let mut car = Car::new(def.clone());
            car.set_surface(track.clone());
            car
        };
        let pilot = Autopilot::racing(&track, &def, Autopilot::RACING_PACE);
        let mut field = Field::new(&track, 12, 0, new_car, &pilot);
        assert_eq!(field.len(), 11);
        assert!(field.rivals.iter().all(|r| r.slot != 0));
        let starts: Vec<_> = field.rivals.iter().map(|r| r.car.position).collect();
        for (i, a) in starts.iter().enumerate() {
            for b in &starts[..i] {
                assert!((*a - *b).length() > 4.0, "two robots on one slot");
            }
        }
        let dt = 1e-3;
        for _ in 0..20_000 {
            field.step(&track, dt);
        }
        assert!((field.time - 20.0).abs() < 1e-6);
        let mut shots = Vec::new();
        field.snapshots(&mut shots);
        assert_eq!(shots.len(), 11);
        for (r, s) in field.rivals.iter().zip(&shots) {
            let speed = r.car.body_velocity().x;
            let loc = track.locate(r.car.position, None);
            assert!(speed > 10.0, "car {} at {speed:.1} m/s after 20 s", r.number);
            assert!(loc.offset.abs() < track.stations()[loc.index].half_width + 0.5, "car {} off the track", r.number);
            assert!(r.timer.in_progress().is_some(), "car {} has not crossed the line", r.number);
            assert_eq!(s.position, r.car.position);
        }
    }

    /// Traffic (APE-32): a robot behind a slower one (0.8 g against 1.1)
    /// follows it for a minute, round Zandvoort's corners, at a safe gap,
    /// and never touches it; the car in focus parked off the track takes
    /// part in the board as it would.
    #[test]
    fn a_robot_follows_a_slower_one_without_touching() {
        let track = track("zandvoort");
        let def = CarDefinition::load(&data(), "cars/ff1600_placeholder.toml").unwrap();
        let new_car = || {
            let mut car = Car::new(def.clone());
            car.set_surface(track.clone());
            car
        };
        let pilot = Autopilot::racing(&track, &def, Autopilot::RACING_PACE);
        // Slots 1 and 2 (left and right, 8 m apart): the car in focus,
        // slot 0, is parked 200 m off the track.
        let mut field = Field::new(&track, 3, 0, new_car, &pilot);
        field.rivals[0].pilot = Autopilot::racing(&track, &def, 0.8);
        let mut focus = new_car();
        focus.place(0.0, 400.0, 0.0);
        let mut contact = touching(&focus, &mut field, &def, &track, None);
        let dt = 1e-3;
        let mut closest = f64::INFINITY;
        for k in 0..60_000 {
            contact.before_step(&mut focus);
            focus.step(&Controls { brake: 1.0, ..Controls::default() }, dt);
            contact.after_step(&focus);
            field.step(&track, dt);
            if k > 5_000 {
                let (a, b) = (track.locate(field.rivals[0].car.position, None), track.locate(field.rivals[1].car.position, None));
                let gap = (a.s - b.s).rem_euclid(track.length());
                closest = closest.min(gap);
            }
        }
        let (slow, follower) = (&field.rivals[0], &field.rivals[1]);
        assert_eq!(follower.touched, 0, "touched for {} ms", follower.touched);
        assert_eq!(slow.touched, 0);
        assert!(closest > 4.3 + 1.0, "closest {closest:.1} m between centres");
        // It kept up: still close behind after the minute.
        let (a, b) = (track.locate(slow.car.position, None), track.locate(follower.car.position, None));
        let gap = (a.s - b.s).rem_euclid(track.length());
        assert!(gap < 40.0, "fell {gap:.0} m behind");
    }

    /// A race (APE-37, APE-35): eight robots (the car in focus one of
    /// them) stand on their brakes through the lights, nobody jumps the
    /// start, every one launches at lights out (the second car 80 m in 6
    /// s, the last 45 m and more behind the others);
    /// they race a lap to the flag and the car in focus's director and the
    /// field's agree on every finish.
    #[test]
    fn a_race_starts_at_lights_out_and_runs_to_the_flag() {
        let track = track("zandvoort");
        let def = CarDefinition::load(&data(), "cars/ff1600_placeholder.toml").unwrap();
        let new_car = |slot: usize| {
            let mut car = Car::new(def.clone());
            car.set_surface(track.clone());
            let (x, y, yaw) = track.grid_slot(slot);
            car.place(x, y, yaw);
            car
        };
        let mut pilot = Autopilot::racing(&track, &def, Autopilot::RACING_PACE);
        let setup = RaceSetup::race(1, 3);
        let mut field = Field::new(&track, 8, 0, || new_car(0), &pilot).with_drivers(&pilot, &def, Autopilot::RACING_PACE).racing(Some(setup), 1);
        let mut focus = new_car(0);
        let mut contact = touching(&focus, &mut field, &def, &track, None);
        let slots: Vec<_> = field.rivals.iter().map(|r| r.car.position).collect();
        let dt = STEP;
        let go = setup.go();
        let mut out = apex_vehicle::CarOutput::default();
        let mut launched = Vec::new();
        let mut k = 0u64;
        // (Done is checked after whole steps: every director then has
        // seen as many.)
        while !contact.race.as_ref().unwrap().done(30.0) && k < 200_000 {
            k += 1;
            contact.before_step(&mut focus);
            contact.race.as_ref().unwrap().drive(0, &mut pilot);
            let c = pilot.controls_in_traffic(&track, &mut focus, &out, &contact.traffic, 0, dt);
            out = focus.step(&c, dt);
            contact.after_step(&focus);
            field.step(&track, dt);
            let t = k as f64 * dt;
            if t < go {
                for (r, p) in field.rivals.iter().zip(&slots) {
                    assert!((r.car.position - *p).length() < 0.2, "#{} rolled {:.2} m before the lights went out", r.number, (r.car.position - *p).length());
                }
            }
            if launched.is_empty() && t >= go + 6.0 {
                launched = field.rivals.iter().zip(&slots).map(|(r, p)| (r.car.position - *p).length()).collect();
            }
        }
        let mean = launched.iter().sum::<f64>() / launched.len() as f64;
        println!("6 s after lights out: {launched:.0?} m, mean {mean:.1} m");
        // The front row's clear road, the back held up by the cars ahead.
        assert!(launched[0] > 80.0 && launched.iter().all(|&d| d > 45.0), "{launched:.0?}");
        let (mine, theirs) = (contact.race.as_ref().unwrap(), field.race().unwrap());
        assert_eq!(mine.phase, crate::race::Phase::Over, "{:?}", mine.results());
        assert!(mine.entries.iter().all(|e| !e.jumped && e.laps.len() == 1));
        assert_eq!(mine.entries, theirs.entries);
        println!("{}", mine.results().join("\n"));
    }

    /// Overtaking (APE-33): a robot behind a slower one (1.0 g against
    /// 1.1) presses it until it makes room, gets past cleanly within four
    /// minutes and pulls away.
    #[test]
    fn a_faster_robot_passes_a_slower_one_cleanly() {
        passes_cleanly(1.0);
    }

    /// The same with a much slower car (0.9 g against 1.1, APE-163): the
    /// faster car is alongside sooner, so where the slower car's line runs
    /// along the track edge it must not be squeezed into it.
    #[test]
    fn a_much_faster_robot_passes_a_slower_one_cleanly() {
        passes_cleanly(0.9);
    }

    /// A robot at 1.1 g behind one at `slow_g` gets past within four
    /// minutes, with no contact, and pulls away.
    fn passes_cleanly(slow_g: f64) {
        let track = track("zandvoort");
        let def = CarDefinition::load(&data(), "cars/ff1600_placeholder.toml").unwrap();
        let new_car = || {
            let mut car = Car::new(def.clone());
            car.set_surface(track.clone());
            car
        };
        let pilot = Autopilot::racing(&track, &def, Autopilot::RACING_PACE);
        let mut field = Field::new(&track, 3, 0, new_car, &pilot);
        field.rivals[0].pilot = Autopilot::racing(&track, &def, slow_g);
        let mut focus = new_car();
        focus.place(0.0, 400.0, 0.0);
        let mut contact = touching(&focus, &mut field, &def, &track, None);
        let dt = 1e-3;
        let mut passed_at = None;
        let mut hints = [None, None];
        let mut progress = [0.0f64; 2];
        let mut last = [f64::NAN; 2];
        for k in 0..240_000 {
            contact.before_step(&mut focus);
            focus.step(&Controls { brake: 1.0, ..Controls::default() }, dt);
            contact.after_step(&focus);
            field.step(&track, dt);
            for i in 0..2 {
                let loc = track.locate(field.rivals[i].car.position, hints[i]);
                hints[i] = Some(loc.index);
                let len = track.length();
                if last[i].is_nan() {
                    // From the grid, behind the line.
                    progress[i] = loc.s - if loc.s > 0.5 * len { len } else { 0.0 };
                } else {
                    progress[i] += (loc.s - last[i] + 0.5 * len).rem_euclid(len) - 0.5 * len;
                }
                last[i] = loc.s;
            }
            if passed_at.is_none() && progress[1] > progress[0] + 1.0 && k > 1000 {
                passed_at = Some(k as f64 * dt);
            }
        }
        let (slow, fast) = (&field.rivals[0], &field.rivals[1]);
        println!("{slow_g} g: passed at {passed_at:?} s, room made {} times, touched {} / {} ms", slow.pilot.made_room, slow.touched, fast.touched);
        assert!(passed_at.is_some(), "never got past; the slow car made room {} times", slow.pilot.made_room);
        assert_eq!((slow.touched, fast.touched), (0, 0), "touched");
        assert!(progress[1] > progress[0] + 20.0, "pulled away: {:.0} m", progress[1] - progress[0]);
    }

    /// Recovery (APE-36): a robot left facing the wrong way on the track
    /// is put back by its marshal once the start has settled, then drives
    /// off along the lap with the other.
    #[test]
    fn a_robot_facing_the_wrong_way_is_put_back_and_drives_on() {
        let track = track("zandvoort");
        let def = CarDefinition::load(&data(), "cars/ff1600_placeholder.toml").unwrap();
        let new_car = || {
            let mut car = Car::new(def.clone());
            car.set_surface(track.clone());
            car
        };
        let pilot = Autopilot::racing(&track, &def, Autopilot::RACING_PACE);
        let mut field = Field::new(&track, 3, 0, new_car, &pilot);
        // The first robot turned round on its slot.
        let (x, y, yaw) = track.grid_slot(1);
        field.rivals[0].car.place(x, y, yaw + std::f64::consts::PI);
        let mut focus = new_car();
        focus.place(0.0, 400.0, 0.0);
        let mut contact = touching(&focus, &mut field, &def, &track, None);
        // It stays put (on its brakes) until the marshal has turned it
        // round: left to itself it may U-turn across the grass.
        field.rivals[0].pilot.hold = true;
        for _ in 0..30_000 {
            field.rivals[0].pilot.hold &= field.rivals[0].marshal.rescues == 0;
            contact.before_step(&mut focus);
            focus.step(&Controls { brake: 1.0, ..Controls::default() }, 1e-3);
            contact.after_step(&focus);
            field.step(&track, 1e-3);
        }
        let r = &field.rivals[0];
        assert!(r.marshal.rescues >= 1, "never put back");
        let loc = track.locate(r.car.position, None);
        let t = track.stations()[loc.index].tangent;
        let along = r.car.velocity.x * t.x + r.car.velocity.y * t.y;
        assert!(along > 10.0, "not driving along the lap: {along:.1} m/s");
        assert!(loc.offset.abs() < track.stations()[loc.index].half_width, "off the track");
        assert_eq!(field.rivals[1].touched, 0, "the other robot was hit");
    }

    /// Recovery under its own power (APE-234): a robot left facing the
    /// wrong way on the track, beside another on the grid, waits for it to
    /// go, turns round in a few moves and drives on along the lap; its
    /// marshal never steps in and no car touches another.
    ///
    /// Ignored: on Zandvoort's grid the robot behind (slot 2) stops 6 m
    /// short of the wrong-way one (slot 1) instead of driving past it, and
    /// each waits for the other for good (APE-350). On Apex Park's grid it
    /// passed.
    #[test]
    #[ignore = "APE-350: two robots on Zandvoort's grid wait for each other"]
    fn a_robot_facing_the_wrong_way_turns_round_by_itself() {
        let track = track("zandvoort");
        let def = CarDefinition::load(&data(), "cars/ff1600_placeholder.toml").unwrap();
        let new_car = || {
            let mut car = Car::new(def.clone());
            car.set_surface(track.clone());
            car
        };
        let pilot = Autopilot::racing(&track, &def, Autopilot::RACING_PACE);
        let mut field = Field::new(&track, 3, 0, new_car, &pilot);
        let (x, y, yaw) = track.grid_slot(1);
        field.rivals[0].car.place(x, y, yaw + std::f64::consts::PI);
        let mut focus = new_car();
        focus.place(0.0, 400.0, 0.0);
        let mut contact = touching(&focus, &mut field, &def, &track, None);
        let mut turned_at = None;
        let mut hint = None;
        for k in 0..40_000 {
            contact.before_step(&mut focus);
            focus.step(&Controls { brake: 1.0, ..Controls::default() }, 1e-3);
            contact.after_step(&focus);
            field.step(&track, 1e-3);
            let r = &field.rivals[0];
            let loc = track.locate(r.car.position, hint);
            hint = Some(loc.index);
            let t = track.stations()[loc.index].tangent;
            let along = r.car.velocity.x * t.x + r.car.velocity.y * t.y;
            if turned_at.is_none() && along > 5.0 {
                turned_at = Some(k as f64 * 1e-3);
            }
        }
        let r = &field.rivals[0];
        let loc = track.locate(r.car.position, None);
        let t = track.stations()[loc.index].tangent;
        let along = r.car.velocity.x * t.x + r.car.velocity.y * t.y;
        println!("driving along the lap from {turned_at:?} s; now {along:.1} m/s at s = {:.0} m, {:.1} m across; touched {} / {} ms", loc.s, loc.offset, r.touched, field.rivals[1].touched);
        assert_eq!(r.marshal.rescues, 0, "the marshal put it back");
        assert!(along > 10.0, "not driving along the lap: {along:.1} m/s");
        assert!(loc.offset.abs() < track.stations()[loc.index].half_width, "off the track");
        assert_eq!((r.touched, field.rivals[1].touched), (0, 0), "touched");
    }

    /// Stepped on its own thread, told the steps in uneven bursts, the
    /// field ends exactly where it does stepped inline.
    #[test]
    fn a_field_on_its_own_thread_ends_where_an_inline_one_does() {
        let track = track("zandvoort");
        let def = CarDefinition::load(&data(), "cars/ff1600_placeholder.toml").unwrap();
        let new_car = || {
            let mut car = Car::new(def.clone());
            car.set_surface(track.clone());
            car
        };
        let pilot = Autopilot::racing(&track, &def, Autopilot::RACING_PACE);
        let dt = 1e-3;
        let steps = 3000u64;
        let mut inline = Field::new(&track, 4, 1, new_car, &pilot);
        for _ in 0..steps {
            inline.step(&track, dt);
        }
        let published = Arc::new(AtomicU64::new(0));
        let p = Arc::clone(&published);
        let threaded = FieldThread::start(Field::new(&track, 4, 1, new_car, &pilot), track.clone(), dt, move |s, _| {
            p.fetch_add(s.len() as u64, Ordering::Relaxed);
        })
        .unwrap();
        let mut k = 0;
        while k < steps {
            k = (k + 1 + k % 7).min(steps);
            threaded.advance_to(k);
        }
        let field = threaded.stop().expect("field thread");
        assert!((field.time - steps as f64 * dt).abs() < 1e-9, "stopped at {} s", field.time);
        assert!(published.load(Ordering::Relaxed) >= 3);
        for (a, b) in inline.rivals.iter().zip(&field.rivals) {
            assert_eq!(a.car.state_digest(), b.car.state_digest(), "car {}", a.number);
        }
        assert_eq!(inline.digest(), field.digest());
        // Split across threads, the digest folds the same.
        let mut parts = Field::new(&track, 4, 1, new_car, &pilot).split(2);
        for p in &mut parts {
            for _ in 0..steps {
                p.step(&track, dt);
            }
        }
        assert_eq!(parts.iter().fold(0xCBF2_9CE4_8422_2325, |h, p| p.fold_digest(h)), inline.digest());
    }
}
