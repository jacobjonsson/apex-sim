use apex_core::fmath::PortableMath;
use super::{Params, Site};
use crate::autopilot::{Autopilot, OnTrack};
use crate::laps::wheel_contacts;
use crate::marshal::Marshal;
use crate::trace::{self, What};
use crate::walls::Barriers;
use apex_track::{LapTimer, Track};
use apex_vehicle::contact::ContactParams;
use apex_vehicle::invariants::{self, Limits};
use apex_vehicle::{Car, CarOutput, Controls};
use std::sync::Arc;

pub const DT: f64 = 1e-3;

pub type Script = Box<dyn FnMut(&mut Ctx<'_>) -> Option<Controls>>;

pub struct Ctx<'a> {
    pub t: f64,
    pub car: &'a mut Car,
    pub out: &'a CarOutput,
    pub track: &'a Track,
    pub site: &'a Site,
}

pub struct Setup {
    pub site: Arc<Site>,
    pub focus: Car,
    pub pilot: Autopilot,
    script: Option<Script>,
    params: Params,
    marshal_scripted: bool,
}

impl Setup {
    pub fn new(site: &Arc<Site>, warm: bool, params: &Params) -> Self {
        let pilot = Autopilot::with_plan(Arc::clone(&site.plan));
        let mut focus = site.new_car(warm);
        let (x, y, yaw) = site.track.grid_slot(0);
        focus.place(x, y, yaw);
        Self { site: Arc::clone(site), focus, pilot, script: None, params: params.clone(), marshal_scripted: true }
    }

    pub fn place(&mut self, s: f64, offset: f64, yaw: f64, speed: f64) {
        let track = Arc::clone(&self.site.track);
        let st = track.stations()[track.station_index(s.rem_euclid(track.length()))];
        let p = st.centre + st.left * offset;
        self.focus.place(p.x, p.y, st.tangent.y.patan2(st.tangent.x) + yaw);
        if speed > 0.0 {
            self.focus.set_speed(speed);
        }
    }


    pub fn pace(&mut self, pace_g: f64) {
        let plan = Arc::new(self.site.plan.repaced(&self.site.def, pace_g));
        self.pilot = Autopilot::with_plan(plan);
    }

    pub fn script(&mut self, script: impl FnMut(&mut Ctx<'_>) -> Option<Controls> + 'static) {
        self.script = Some(Box::new(script));
    }

    pub fn turn_over(&mut self, roll: f64, lift: f64) {
        let car = &mut self.focus;
        car.state.orientation = car.state.orientation * apex_core::math::Quat::from_axis_angle(apex_core::math::Vec3::X, roll);
        car.state.position.z += lift;
    }

    pub fn marshal_scripted(&mut self, on: bool) {
        self.marshal_scripted = on;
    }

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
            marks: Vec::with_capacity(16),
            spins: Vec::with_capacity(64),
            scripted,
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct Watch {
    spin: Option<f64>,
    caught: f64,
    off: Option<f64>,
}

const SPIN_SLIP: f64 = 45.0;
const SPIN_SPEED: f64 = 4.0;
const CAUGHT_SLIP: f64 = 12.0;
const OFF_BEYOND: f64 = 1.0;
const ON_BEYOND: f64 = 0.6;
const REHINT: f64 = 20.0;

pub struct World {
    pub site: Arc<Site>,
    pub focus: Car,
    pub pilot: Autopilot,
    out: CarOutput,
    controls: Controls,
    script: Option<Script>,
    marshal: Marshal,
    pub timer: LapTimer,
    pub barriers: Barriers,
    pub t: f64,
    pub steps: u64,
    hint: Option<usize>,
    at: OnTrack,
    progress: f64,
    watch: Watch,
    pub marks: Vec<(f64, &'static str)>,
    pub spins: Vec<f64>,
    pub scripted: bool,
    pub breach: Option<Breach>,
    inject: Option<invariants::Inject>,
    marshal_scripted: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Breach {
    pub t: f64,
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
    pub fn focus_step(&self) -> (&CarOutput, &Controls) {
        (&self.out, &self.controls)
    }

    pub fn track(&self) -> &Arc<Track> {
        &self.site.track
    }

    pub fn at(&self) -> OnTrack {
        self.at
    }

    pub fn progress(&self) -> f64 {
        self.progress
    }


    pub fn rescues(&self) -> u32 {
        self.marshal.rescues
    }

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

    fn check_invariants(&mut self, out: Option<CarOutput>) {
        if let Some(v) = invariants::check(&self.focus, out.as_ref(), &Limits::default()).into_iter().next() {
            let b = Breach { t: self.t, step: self.steps, invariant: v.invariant, detail: v.detail.clone(), state: invariants::snapshot(&self.focus, out.as_ref()) };
            trace::emit(0, What::Invariant { name: v.invariant, detail: v.detail });
            self.breach = Some(b);
        }
    }

    pub fn step(&mut self) {
        if self.breach.is_some() {
            return;
        }
        if let Some(i) = self.inject
            && i.step == self.steps
        {
            i.fault.apply(&mut self.focus);
            trace::emit(0, What::Fault(i));
            self.check_invariants(None);
            if self.breach.is_some() {
                return;
            }
        }
        self.steps += 1;
        self.t = self.steps as f64 * DT;
        trace::tick(self.t);
        let track = Arc::clone(&self.site.track);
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

    fn watch(&mut self) {
        let track = Arc::clone(&self.site.track);
        let len = track.length();
        let car = &self.focus;
        let (mut at, mut index) = OnTrack::of(&track, car, self.hint);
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
        let speed = bv.x.phypot(bv.y);
        let slip = bv.y.patan2(bv.x).to_degrees().abs();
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

    pub fn upright(&self) -> bool {
        self.focus.upright()
    }
}

pub const NO_CAR: usize = u32::MAX as usize;
