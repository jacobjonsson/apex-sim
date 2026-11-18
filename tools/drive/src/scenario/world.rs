//! A scenario's car and how it steps: a robot, or a script for its first
//! seconds, stepped on this thread as `drive lap` steps its robot, so it
//! drives exactly as it does there. A watcher reports what no decision in
//! the code reports by itself: off the track and back, spins; and after
//! every step the car's physical invariants are checked (APE-334,
//! `apex_vehicle::invariants`): the first broken one ends the run, with
//! the step and the car's state.

use super::{Params, Site};
use crate::autopilot::{Autopilot, OnTrack};
use crate::laps::wheel_contacts;
use crate::marshal::Marshal;
use crate::trace::{self, What};
use crate::walls::Barriers;
use apex_core::math::Vec3;
use apex_track::{LapTimer, Track};
use apex_vehicle::contact::ContactParams;
use apex_vehicle::invariants::{self, Limits};
use apex_vehicle::{Car, CarOutput, Controls};
use std::sync::Arc;

/// The physics step [s].
pub const DT: f64 = 1e-3;

/// Controls for the car (None: its robot drives), from what [`Ctx`] shows.
pub type Script = Box<dyn FnMut(&mut Ctx<'_>) -> Option<Controls>>;

/// What a [`Script`] sees before each step: the time [s], the car
/// (mutable, to shift its gears), its last step's output, the track and
/// the site (the reference robot's plan).
pub struct Ctx<'a> {
    pub t: f64,
    pub car: &'a mut Car,
    pub out: &'a CarOutput,
    pub track: &'a Track,
    pub site: &'a Site,
}

/// The car before the start: placed, its robot chosen.
pub struct Setup {
    pub site: Arc<Site>,
    pub focus: Car,
    pub pilot: Autopilot,
    script: Option<Script>,
    params: Params,
    /// The marshal may put the car back while its script drives it
    /// (true: the scenarios in code; specs leave a scripted car to its
    /// timeline).
    marshal_scripted: bool,
}

impl Setup {
    /// The car at the track's first grid slot, driven by the reference
    /// robot (the plan exactly, every lap); tires and brakes `warm` (as
    /// after an out-lap) or at the air's temperature.
    pub fn new(site: &Arc<Site>, warm: bool, params: &Params) -> Self {
        let pilot = Autopilot::with_plan(Arc::clone(&site.plan));
        let mut focus = site.new_car(warm);
        let (x, y, yaw) = site.track.grid_slot(0);
        focus.place(x, y, yaw);
        Self { site: Arc::clone(site), focus, pilot, script: None, params: params.clone(), marshal_scripted: true }
    }

    /// The car at `s` [m] along the lap, `offset` [m] left of the
    /// centreline, turned `yaw` [rad] from the lap's direction, rolling
    /// along its heading at `speed` [m/s].
    pub fn place(&mut self, s: f64, offset: f64, yaw: f64, speed: f64) {
        let track = Arc::clone(&self.site.track);
        let st = track.stations()[track.station_index(s.rem_euclid(track.length()))];
        let p = st.centre + st.left * offset;
        self.focus.place(p.x, p.y, st.tangent.y.atan2(st.tangent.x) + yaw);
        if speed > 0.0 {
            self.focus.set_speed(speed);
        }
    }


    /// The robot plans its speeds at `pace_g` [g] on the shared line.
    pub fn pace(&mut self, pace_g: f64) {
        let plan = Arc::new(self.site.plan.repaced(&self.site.def, pace_g));
        self.pilot = Autopilot::with_plan(plan);
    }

    /// The car drives by `script` while it gives controls.
    pub fn script(&mut self, script: impl FnMut(&mut Ctx<'_>) -> Option<Controls> + 'static) {
        self.script = Some(Box::new(script));
    }

    /// Whether the marshal may put the car back while its script drives it.
    pub fn marshal_scripted(&mut self, on: bool) {
        self.marshal_scripted = on;
    }

    /// The car as set up, touching the barriers.
    pub fn start(self) -> World {
        let Setup { site, focus, pilot, script, params, marshal_scripted } = self;
        let barriers = Barriers::new(&site.def, site.walls.clone(), params.contact(ContactParams::default()));
        let scripted = script.is_some();
        let (at, _) = OnTrack::of(&site.track, &focus, None);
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
            barriers,
            t: 0.0,
            steps: 0,
            hint: None,
            at,
            progress: 0.0,
            watch: Watch::default(),
            // Room for a run's marks and spins: a step that records one
            // allocates nothing.
            marks: Vec::with_capacity(16),
            spins: Vec::with_capacity(64),
            scripted,
        }
    }
}

/// Spin and off-track watch on the car.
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

/// The car running.
pub struct World {
    pub site: Arc<Site>,
    pub focus: Car,
    pub pilot: Autopilot,
    out: CarOutput,
    /// What the car was last driven with (its script's or its robot's).
    controls: Controls,
    script: Option<Script>,
    marshal: Marshal,
    pub timer: LapTimer,
    pub barriers: Barriers,
    /// Simulated time [s] and steps taken.
    pub t: f64,
    pub steps: u64,
    hint: Option<usize>,
    /// Where the car is, after the last step.
    at: OnTrack,
    /// Distance it has covered along the lap since the start [m].
    progress: f64,
    watch: Watch,
    /// What the scenario marked, and when [s].
    pub marks: Vec<(f64, &'static str)>,
    /// The time [s] of each spin's start.
    pub spins: Vec<f64>,
    /// The car is still on its script.
    pub scripted: bool,
    /// The first invariant it broke (the run ends there).
    pub breach: Option<Breach>,
    /// A fault put into the car before a step (`--inject`).
    inject: Option<invariants::Inject>,
    /// The marshal may put the car back while its script drives it.
    marshal_scripted: bool,
}

/// An invariant broken: when, which and what exactly, and the car's
/// state then.
#[derive(Debug, Clone, PartialEq)]
pub struct Breach {
    pub t: f64,
    /// Steps taken when it was found.
    pub step: u64,
    pub invariant: &'static str,
    pub detail: String,
    pub state: String,
}

impl std::fmt::Display for Breach {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "c0 {} at {:.3} s (step {}): {}", self.invariant, self.t, self.step, self.detail)
    }
}

impl World {
    /// The car's last step: what it put out, and the controls it was
    /// driven with.
    pub fn focus_step(&self) -> (&CarOutput, &Controls) {
        (&self.out, &self.controls)
    }

    pub fn track(&self) -> &Arc<Track> {
        &self.site.track
    }

    /// Where the car is (along the lap, across, speed along).
    pub fn at(&self) -> OnTrack {
        self.at
    }

    /// Distance the car covered along the lap since the start [m].
    pub fn progress(&self) -> f64 {
        self.progress
    }


    /// Times the marshal put the car back.
    pub fn rescues(&self) -> u32 {
        self.marshal.rescues
    }

    /// Mark `what` now (once), in the trace too.
    pub fn mark(&mut self, what: &'static str) {
        if !self.marked(what) {
            self.marks.push((self.t, what));
            trace::emit(NO_CAR, What::Note(what));
        }
    }


    pub fn marked(&self, what: &str) -> bool {
        self.marks.iter().any(|m| m.1 == what)
    }

    pub fn mark_time(&self, what: &str) -> Option<f64> {
        self.marks.iter().find(|m| m.1 == what).map(|m| m.0)
    }

    /// Check the car's invariants (with `out` if given); keep the first
    /// broken.
    fn check_invariants(&mut self, out: Option<CarOutput>) {
        if let Some(v) = invariants::check(&self.focus, out.as_ref(), &Limits::default()).into_iter().next() {
            let b = Breach { t: self.t, step: self.steps, invariant: v.invariant, detail: v.detail.clone(), state: invariants::snapshot(&self.focus, out.as_ref()) };
            trace::emit(0, What::Invariant { name: v.invariant, detail: v.detail });
            self.breach = Some(b);
        }
    }

    /// One physics step (none once an invariant is broken).
    pub fn step(&mut self) {
        if self.breach.is_some() {
            return;
        }
        if let Some(i) = self.inject
            && i.step == self.steps
        {
            i.fault.apply(&mut self.focus);
            trace::emit(0, What::Fault(i));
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
        // As `drive lap` steps its robot: the barriers, the marshal, the
        // controls, the step.
        self.barriers.before_step(&mut self.focus);
        let (here, _) = OnTrack::of(&track, &self.focus, None);
        let marshal = self.marshal_scripted || !self.scripted;
        if marshal && let Some((x, y, yaw)) = self.marshal.step(&track, &self.focus, &here, self.pilot.self_help(), DT) {
            self.focus.place(x, y, yaw);
            self.pilot.reset();
        }
        let site = Arc::clone(&self.site);
        let scripted = self.script.as_mut().and_then(|s| s(&mut Ctx { t: self.t, car: &mut self.focus, out: &self.out, track: &track, site: &site }));
        if self.scripted && scripted.is_none() {
            trace::emit(0, What::Note("script over: the robot drives"));
        }
        self.scripted = scripted.is_some();
        let controls = match scripted {
            Some(c) => c,
            None => self.pilot.controls(&track, &mut self.focus, &self.out, DT),
        };
        self.controls = controls;
        self.out = self.focus.step(&controls, DT);
        let ev = self.timer.update(&track, self.focus.state.position, Some(&wheel_contacts(&self.focus, &self.out)), self.t);
        trace::timing(0, &self.timer, &ev);
        self.check_invariants(Some(self.out));
        if self.breach.is_none() {
            self.watch();
        }
    }

    /// Where the car is now; spins and offs.
    fn watch(&mut self) {
        let track = Arc::clone(&self.site.track);
        let len = track.length();
        let car = &self.focus;
        let (mut at, mut index) = OnTrack::of(&track, car, self.hint);
        // Far off the hinted stretch (put back somewhere else, or between
        // two stretches of the lap that run side by side): the nearest
        // station over the whole lap, if nearer (APE-335).
        if at.offset.abs() > track.stations()[index].half_width + REHINT {
            let (g, gi) = OnTrack::of(&track, car, None);
            if g.offset.abs() < at.offset.abs() {
                (at, index) = (g, gi);
            }
        }
        self.hint = Some(index);
        let d = (at.s - self.at.s + 0.5 * len).rem_euclid(len) - 0.5 * len;
        self.progress += d;
        self.at = at;
        let bv = car.body_velocity();
        let speed = bv.x.hypot(bv.y);
        let slip = bv.y.atan2(bv.x).to_degrees().abs();
        let w = &mut self.watch;
        let t = self.t;
        match w.spin {
            None if speed > SPIN_SPEED && slip > SPIN_SLIP => {
                w.spin = Some(t);
                w.caught = 0.0;
                self.spins.push(t);
                trace::emit(0, What::Spin { slip, speed });
            }
            Some(since) => {
                w.caught = if slip < CAUGHT_SLIP && speed > SPIN_SPEED { w.caught + DT } else { 0.0 };
                if speed < 1.0 || w.caught > 0.3 {
                    w.spin = None;
                    trace::emit(0, What::SpinEnd { dur: t - since, stopped: speed < 1.0 });
                }
            }
            None => {}
        }
        let beyond = at.offset.abs() - track.stations()[index].half_width;
        match w.off {
            None if beyond > OFF_BEYOND => {
                w.off = Some(t);
                trace::emit(0, What::Off { left: at.offset > 0.0, beyond });
            }
            Some(since) if beyond < ON_BEYOND => {
                w.off = None;
                trace::emit(0, What::OffEnd { dur: t - since });
            }
            _ => {}
        }
    }

    /// The car upright (its roof up).
    pub fn upright(&self) -> bool {
        self.focus.state.orientation.rotate(Vec3::Z).z > 0.5
    }
}

/// Events about no one car (a scenario's marks).
pub const NO_CAR: usize = u32::MAX as usize;
