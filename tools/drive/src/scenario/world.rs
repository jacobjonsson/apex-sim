//! A scenario's cars and how they step: car 0 is the car in focus (a
//! robot, or a script for its first seconds), cars 1.. the field's robots,
//! stepped inline on this thread in the order `drive lap` steps them, so
//! they drive exactly as they do there. Watchers on every car report what
//! no decision in the code reports by itself: off the track and back,
//! spins, passes; and after every step every car's physical invariants
//! are checked (APE-334, `apex_vehicle::invariants`): the first broken one
//! ends the run, with the step, the car and its state.

use super::{Params, Site};
use crate::autopilot::{Autopilot, Driver, Traffic};
use crate::field::{self, Field, board::FocusContact, marshal::Marshal};
use crate::laps::wheel_contacts;
use crate::race::RaceSetup;
use crate::trace::{self, What};
use apex_core::math::Vec3;
use apex_track::{LapTimer, Track};
use apex_vehicle::contact::ContactParams;
use apex_vehicle::invariants::{self, Limits};
use apex_vehicle::{Car, CarOutput, Controls};
use std::sync::Arc;

/// The physics step [s].
pub const DT: f64 = field::STEP;

/// Controls for car 0 (None: its robot drives), from what [`Ctx`] shows.
pub type Script = Box<dyn FnMut(&mut Ctx<'_>) -> Option<Controls>>;

/// What a [`Script`] sees before each step: the time [s], car 0 (mutable,
/// to shift its gears), its last step's output, the track, every car where
/// it was after the last step (car 0 first; empty for a car alone), the
/// run's parameters and the site (the reference robot's plan).
pub struct Ctx<'a> {
    pub t: f64,
    pub car: &'a mut Car,
    pub out: &'a CarOutput,
    pub track: &'a Track,
    pub traffic: &'a [Traffic],
    pub params: &'a Params,
    pub site: &'a Site,
}

/// The cars before the start: placed, their robots chosen.
pub struct Setup {
    pub site: Arc<Site>,
    pub focus: Car,
    pub pilot: Autopilot,
    pub field: Field,
    script: Option<Script>,
    race: Option<RaceSetup>,
    params: Params,
    /// The marshal may put car 0 back while its script drives it (true:
    /// the scenarios in code; specs leave a scripted car to its timeline).
    marshal_scripted: bool,
}

impl Setup {
    /// `n` cars on the grid, car 0 on pole, each driven by the reference
    /// robot (the plan exactly, every lap); tires and brakes `warm` (as
    /// after an out-lap) or at the air's temperature.
    pub fn grid(site: &Arc<Site>, n: usize, warm: bool, params: &Params) -> Self {
        let track = &site.track;
        let pilot = Autopilot::with_plan(Arc::clone(&site.plan));
        let mut focus = site.new_car(warm);
        let (x, y, yaw) = track.grid_slot(0);
        focus.place(x, y, yaw);
        let field = Field::new(track, n.max(1), 0, || site.new_car(warm), &pilot);
        Self { site: Arc::clone(site), focus, pilot, field, script: None, race: None, params: params.clone(), marshal_scripted: true }
    }

    pub fn car(&mut self, k: usize) -> &mut Car {
        if k == 0 { &mut self.focus } else { &mut self.field.rivals[k - 1].car }
    }

    pub fn pilot(&mut self, k: usize) -> &mut Autopilot {
        if k == 0 { &mut self.pilot } else { &mut self.field.rivals[k - 1].pilot }
    }

    /// Car `k` at `s` [m] along the lap, `offset` [m] left of the
    /// centreline, turned `yaw` [rad] from the lap's direction, rolling
    /// along its heading at `speed` [m/s].
    pub fn place(&mut self, k: usize, s: f64, offset: f64, yaw: f64, speed: f64) {
        let track = Arc::clone(&self.site.track);
        let st = track.stations()[track.station_index(s.rem_euclid(track.length()))];
        let p = st.centre + st.left * offset;
        let car = self.car(k);
        car.place(p.x, p.y, st.tangent.y.atan2(st.tangent.x) + yaw);
        if speed > 0.0 {
            car.set_speed(speed);
        }
    }

    /// Car `k` on the racing line at `s` [m] (plus `across` [m]), facing
    /// along it, at its robot's planned speed there times `share`.
    pub fn place_on_line(&mut self, k: usize, s: f64, across: f64, share: f64) {
        let (offset, _) = self.site.line_at(s);
        let track = Arc::clone(&self.site.track);
        let i = track.station_index(s.rem_euclid(track.length()));
        let (t, st) = (self.site.plan.line.tangents[i], track.stations()[i]);
        let yaw = (st.tangent.x * t.y - st.tangent.y * t.x).atan2(st.tangent.x * t.x + st.tangent.y * t.y);
        let u = s.rem_euclid(track.length()) / (track.length() / track.stations().len() as f64);
        let speed = self.pilot(k).plan().map_or(0.0, |p| p.speed_at(u, None).0);
        self.place(k, s, offset + across, yaw, speed * share);
    }

    /// A number for the scenario's own use (not a `--set` key).
    pub fn set_param(&mut self, key: &str, value: f64) {
        self.params.put(key, value);
    }

    /// Car `k`'s robot plans its speeds at `pace_g` [g] on the shared line.
    pub fn pace(&mut self, k: usize, pace_g: f64) {
        let plan = Arc::new(self.site.plan.repaced(&self.site.def, pace_g));
        *self.pilot(k) = Autopilot::with_plan(plan);
    }

    /// Every robot its own driver, from its race number (APE-34, as
    /// `drive lap --field`): car k's number from `grid` (slot order).
    pub fn drivers(&mut self, grid: &[u32]) {
        let pace = self.site.plan.grip.lateral / apex_vehicle::GRAVITY;
        let field = std::mem::take(&mut self.field);
        self.field = field.numbered(Some(grid)).with_drivers(&self.pilot, &self.site.def, pace);
        let number = grid[0];
        let driver = Driver::of(number);
        let mut p = Autopilot::with_plan(Arc::new(self.site.plan.repaced(&self.site.def, pace * driver.pace)));
        p.driver = driver;
        self.pilot = p;
        self.field.focus_number = number;
    }

    /// Car 0 drives by `script` while it gives controls.
    pub fn script(&mut self, script: impl FnMut(&mut Ctx<'_>) -> Option<Controls> + 'static) {
        self.script = Some(Box::new(script));
    }

    /// Whether the marshal may put car 0 back while its script drives it.
    pub fn marshal_scripted(&mut self, on: bool) {
        self.marshal_scripted = on;
    }

    /// A race (lights, flags) for the whole field.
    pub fn race(&mut self, setup: RaceSetup) {
        self.race = Some(setup);
    }

    /// The cars as set up, touching each other and the barriers.
    pub fn start(self) -> World {
        let Setup { site, focus, mut pilot, field, script, race, params, marshal_scripted } = self;
        let number = field.focus_number.max(1);
        let mut field = field.racing(race, number);
        // `--set driver.*`: every robot.
        for r in field.rivals.iter_mut() {
            params.driver(&mut r.pilot.driver);
        }
        params.driver(&mut pilot.driver);
        let contact_params = params.contact(ContactParams::default());
        let contact = field::touching_with(&focus, &mut field, &site.def, &site.track, site.walls.clone(), contact_params);
        let n = 1 + field.len();
        let scripted = script.is_some();
        let starts: Vec<Traffic> = (0..n).map(|k| locate(&site.track, if k == 0 { &focus } else { &field.rivals[k - 1].car }, None).0).collect();
        let inject = params.inject;
        World {
            site,
            focus,
            pilot,
            breach: None,
            inject,
            marshal_scripted,
            out: CarOutput::default(),
            controls: Controls::default(),
            script,
            marshal: Marshal::default(),
            timer: LapTimer::new(),
            field,
            contact,
            params,
            t: 0.0,
            steps: 0,
            hints: vec![None; n],
            at: starts.clone(),
            start_s: starts.iter().map(|t| t.s).collect(),
            progress: vec![0.0; n],
            watch: vec![Watch::default(); n],
            passes: Vec::new(),
            order: Vec::new(),
            marks: Vec::new(),
            spins: Vec::new(),
            values: Vec::new(),
            scripted,
        }
    }
}

/// Where car `car` is on `track`, as the robots see it; its station.
fn locate(track: &Track, car: &Car, hint: Option<usize>) -> (Traffic, usize) {
    let loc = track.locate(car.position, hint);
    let t = track.stations()[loc.index].tangent;
    (Traffic { s: loc.s, offset: loc.offset, speed: car.velocity.x * t.x + car.velocity.y * t.y }, loc.index)
}

/// Spin and off-track watch on one car.
#[derive(Debug, Clone, Copy, Default)]
struct Watch {
    spin: Option<f64>,
    caught: f64,
    off: Option<f64>,
}

/// Velocity this far off the heading [deg] at this speed [m/s] is a spin;
/// caught within this [deg].
const SPIN_SLIP: f64 = 45.0;
const SPIN_SPEED: f64 = 4.0;
const CAUGHT_SLIP: f64 = 12.0;
/// The car's centre this far past the edge is off the track [m] (half a
/// car's width and a little: all four wheels off); back within this.
const OFF_BEYOND: f64 = 1.0;
const ON_BEYOND: f64 = 0.6;
/// A car further than this beyond the edge of its hinted stretch [m] is
/// looked for over the whole lap.
const REHINT: f64 = 20.0;
/// Two cars swapping places within this distance [m] is a pass, once the
/// one behind is this far ahead [m].
const PASS_NEAR: f64 = 20.0;
const PASS_MARGIN: f64 = 0.5;

/// The cars running.
pub struct World {
    pub site: Arc<Site>,
    pub focus: Car,
    pub pilot: Autopilot,
    out: CarOutput,
    /// What car 0 was last driven with (its script's or its robot's).
    controls: Controls,
    script: Option<Script>,
    marshal: Marshal,
    pub timer: LapTimer,
    pub field: Field,
    pub contact: FocusContact,
    pub params: Params,
    /// Simulated time [s] and steps taken.
    pub t: f64,
    pub steps: u64,
    hints: Vec<Option<usize>>,
    /// Every car as the robots see it, after the last step.
    at: Vec<Traffic>,
    start_s: Vec<f64>,
    /// Distance each car has covered along the lap since the start [m].
    progress: Vec<f64>,
    watch: Vec<Watch>,
    /// (time [s], passer, passed).
    pub passes: Vec<(f64, usize, usize)>,
    /// Who is ahead of whom (+1, -1; 0 not yet known), pair by pair.
    order: Vec<i8>,
    /// What the scenario marked, and when [s].
    pub marks: Vec<(f64, &'static str)>,
    /// (time [s], car) of each spin's start.
    pub spins: Vec<(f64, usize)>,
    /// Numbers the scenario keeps for its checks.
    pub values: Vec<(&'static str, f64)>,
    /// Car 0 is still on its script.
    pub scripted: bool,
    /// The first invariant a car broke (the run ends there).
    pub breach: Option<Breach>,
    /// A fault put into car 0 before a step (`--inject`).
    inject: Option<invariants::Inject>,
    /// The marshal may put car 0 back while its script drives it.
    marshal_scripted: bool,
}

/// An invariant broken: when, by which car, which and what exactly, and
/// the car's state then.
#[derive(Debug, Clone, PartialEq)]
pub struct Breach {
    pub t: f64,
    /// Steps taken when it was found.
    pub step: u64,
    pub car: usize,
    pub invariant: &'static str,
    pub detail: String,
    pub state: String,
}

impl std::fmt::Display for Breach {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "c{} {} at {:.3} s (step {}): {}", self.car, self.invariant, self.t, self.step, self.detail)
    }
}

impl World {
    pub fn len(&self) -> usize {
        self.at.len()
    }

    pub fn car(&self, k: usize) -> &Car {
        if k == 0 { &self.focus } else { &self.field.rivals[k - 1].car }
    }

    /// Car `k`, to change (its surface, as the weather changes).
    pub fn car_mut(&mut self, k: usize) -> &mut Car {
        if k == 0 { &mut self.focus } else { &mut self.field.rivals[k - 1].car }
    }

    /// Car 0's last step: what it put out, and the controls it was driven
    /// with.
    pub fn focus_step(&self) -> (&CarOutput, &Controls) {
        (&self.out, &self.controls)
    }

    pub fn track(&self) -> &Arc<Track> {
        &self.site.track
    }

    /// Car `k` as the robots see it (along the lap, across, speed along).
    pub fn at(&self, k: usize) -> Traffic {
        self.at[k]
    }

    /// Distance car `k` covered along the lap since the start [m].
    pub fn progress(&self, k: usize) -> f64 {
        self.progress[k]
    }

    /// Where car `k` is along the lap counted from the line [m], as it
    /// went on from where it started (negative behind the line at the
    /// start; on into the next lap beyond the length).
    pub fn lap_position(&self, k: usize) -> f64 {
        let len = self.track().length();
        let s0 = self.start_s[k];
        (if s0 > 0.5 * len { s0 - len } else { s0 }) + self.progress[k]
    }

    /// Times the marshal put car `k` back.
    pub fn rescues(&self, k: usize) -> u32 {
        if k == 0 { self.marshal.rescues } else { self.field.rivals[k - 1].marshal.rescues }
    }

    /// Mark `what` now (once), in the trace too.
    pub fn mark(&mut self, what: &'static str) {
        if !self.marked(what) {
            self.marks.push((self.t, what));
            trace::emit(NO_CAR, What::Note(what.to_string()));
        }
    }

    /// Keep `value` as `name` for the checks.
    pub fn value(&mut self, name: &'static str, value: f64) {
        match self.values.iter_mut().find(|v| v.0 == name) {
            Some(v) => v.1 = value,
            None => self.values.push((name, value)),
        }
    }

    pub fn marked(&self, what: &str) -> bool {
        self.marks.iter().any(|m| m.1 == what)
    }

    pub fn mark_time(&self, what: &str) -> Option<f64> {
        self.marks.iter().find(|m| m.1 == what).map(|m| m.0)
    }

    /// Check every car's invariants (car 0 with `out` if given, the
    /// others with their last step's); keep the first broken.
    fn check_invariants(&mut self, focus_out: Option<CarOutput>) {
        let limits = Limits::default();
        for k in 0..self.len() {
            let (car, out) = if k == 0 { (&self.focus, focus_out.as_ref()) } else { (&self.field.rivals[k - 1].car, Some(&self.field.rivals[k - 1].out)) };
            if let Some(v) = invariants::check(car, out, &limits).into_iter().next() {
                let b = Breach { t: self.t, step: self.steps, car: k, invariant: v.invariant, detail: v.detail.clone(), state: invariants::snapshot(car, out) };
                trace::emit(k, What::Invariant { name: v.invariant, detail: v.detail });
                self.breach = Some(b);
                return;
            }
        }
    }

    /// One physics step for every car (none once an invariant is broken).
    pub fn step(&mut self) {
        if self.breach.is_some() {
            return;
        }
        if let Some(i) = self.inject
            && i.step == self.steps
        {
            i.fault.apply(&mut self.focus);
            trace::emit(0, What::Note(format!("fault injected: {i}")));
            // Seen before the step would carry it on.
            self.check_invariants(None);
            if self.breach.is_some() {
                return;
            }
        }
        self.steps += 1;
        self.t = self.steps as f64 * DT;
        trace::tick(self.t);
        let track = Arc::clone(&self.site.track);
        // As `drive lap` steps its robot in focus: the contacts, the
        // race, the marshal, the controls, the step; then the field.
        self.contact.before_step(&mut self.focus);
        if let Some(race) = &mut self.contact.race {
            race.drive(0, &mut self.pilot);
            for e in race.events.drain(..) {
                trace::emit(NO_CAR, What::Race(e));
            }
        }
        let others = self.contact.traffic.as_slice();
        let here = others.first().copied().unwrap_or_else(|| locate(&track, &self.focus, None).0);
        let alone = [here];
        let traffic = if others.is_empty() { &alone[..] } else { others };
        let marshal = self.marshal_scripted || !self.scripted;
        if marshal && let Some((x, y, yaw)) = self.marshal.step(&track, &self.focus, &here, traffic, 0, self.pilot.self_help(), DT) {
            self.focus.place(x, y, yaw);
            self.pilot.reset();
        }
        let site = Arc::clone(&self.site);
        let scripted = self.script.as_mut().and_then(|s| {
            s(&mut Ctx { t: self.t, car: &mut self.focus, out: &self.out, track: &track, traffic: &self.contact.traffic, params: &self.params, site: &site })
        });
        if self.scripted && scripted.is_none() {
            trace::emit(0, What::Note("script over: the robot drives".into()));
        }
        self.scripted = scripted.is_some();
        let controls = match scripted {
            Some(c) => c,
            None => self.pilot.controls_in_traffic(&track, &mut self.focus, &self.out, &self.contact.traffic, 0, DT),
        };
        self.controls = controls;
        self.out = self.focus.step(&controls, DT);
        self.contact.after_step(&self.focus);
        let ev = self.timer.update(&track, self.focus.position, Some(&wheel_contacts(&self.focus, &self.out)), self.t);
        trace::timing(0, &self.timer, &ev);
        self.field.step(&track, DT);
        self.check_invariants(Some(self.out));
        if self.breach.is_none() {
            self.watch_all();
        }
    }

    /// Where every car is now; spins, offs and passes.
    fn watch_all(&mut self) {
        let track = Arc::clone(&self.site.track);
        let len = track.length();
        for k in 0..self.len() {
            let car = if k == 0 { &self.focus } else { &self.field.rivals[k - 1].car };
            let (mut at, mut index) = locate(&track, car, self.hints[k]);
            // Far off the hinted stretch (put back somewhere else, or
            // between two stretches of the lap that run side by side): the
            // nearest station over the whole lap, if nearer (APE-335).
            if at.offset.abs() > track.stations()[index].half_width + REHINT {
                let (g, gi) = locate(&track, car, None);
                if g.offset.abs() < at.offset.abs() {
                    (at, index) = (g, gi);
                }
            }
            self.hints[k] = Some(index);
            let d = (at.s - self.at[k].s + 0.5 * len).rem_euclid(len) - 0.5 * len;
            self.progress[k] += d;
            self.at[k] = at;
            let bv = car.body_velocity();
            let speed = bv.x.hypot(bv.y);
            let slip = bv.y.atan2(bv.x).to_degrees().abs();
            let w = &mut self.watch[k];
            let t = self.t;
            match w.spin {
                None if speed > SPIN_SPEED && slip > SPIN_SLIP => {
                    w.spin = Some(t);
                    w.caught = 0.0;
                    self.spins.push((t, k));
                    trace::emit(k, What::Spin { slip, speed });
                }
                Some(since) => {
                    w.caught = if slip < CAUGHT_SLIP && speed > SPIN_SPEED { w.caught + DT } else { 0.0 };
                    if speed < 1.0 || w.caught > 0.3 {
                        w.spin = None;
                        trace::emit(k, What::SpinEnd { dur: t - since, stopped: speed < 1.0 });
                    }
                }
                None => {}
            }
            let beyond = at.offset.abs() - track.stations()[index].half_width;
            match w.off {
                None if beyond > OFF_BEYOND => {
                    w.off = Some(t);
                    trace::emit(k, What::Off { left: at.offset > 0.0, beyond });
                }
                Some(since) if beyond < ON_BEYOND => {
                    w.off = None;
                    trace::emit(k, What::OffEnd { dur: t - since });
                }
                _ => {}
            }
        }
        // Passes: two cars close together swapping places (by more than
        // `PASS_MARGIN` each way, so cars side by side do not swap and
        // swap back every step).
        let n = self.len();
        if self.order.len() != n * n {
            self.order = vec![0; n * n];
        }
        for i in 0..n {
            for j in (i + 1)..n {
                let d = self.lap_position(i) - self.lap_position(j);
                let now = if d > PASS_MARGIN { 1 } else if d < -PASS_MARGIN { -1 } else { 0 };
                let was = self.order[i * n + j];
                if now != 0 && now != was {
                    if was != 0 && d.abs() < PASS_NEAR {
                        let (a, b) = if now > 0 { (i, j) } else { (j, i) };
                        self.passes.push((self.t, a, b));
                        trace::emit(a, What::Pass { passed: b as u32, across: self.at[a].offset - self.at[b].offset });
                    }
                    self.order[i * n + j] = now;
                }
            }
        }
    }

    /// Car `k` upright (its roof up).
    pub fn upright(&self, k: usize) -> bool {
        self.car(k).orientation.rotate(Vec3::Z).z > 0.5
    }
}

/// Events about no one car (the race's news, a scenario's marks).
pub const NO_CAR: usize = u32::MAX as usize;
