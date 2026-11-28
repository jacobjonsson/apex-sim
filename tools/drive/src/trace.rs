use apex_core::fmath::PortableMath;
use apex_core::math::Vec3;
use apex_vehicle::contact::{Contact, Part, WallMap};
use apex_vehicle::invariants::Inject;
use std::cell::{Cell, RefCell};
use std::fmt;

thread_local! {
    static ON: Cell<bool> = const { Cell::new(false) };
    static SINK: RefCell<Sink> = const { RefCell::new(Sink::new()) };
}

const MAX_CAR: usize = 1 << 12;

pub const DEBOUNCE: f64 = 0.25;

#[inline]
pub fn on() -> bool {
    ON.with(Cell::get)
}

pub fn start() {
    SINK.with_borrow_mut(|s| *s = Sink::sized());
    ON.with(|o| o.set(true));
}

pub fn finish() -> Vec<Event> {
    ON.with(|o| o.set(false));
    SINK.with_borrow_mut(|s| {
        s.close_all();
        let mut events = std::mem::take(&mut s.events);
        events.sort_by(|a, b| a.t.total_cmp(&b.t));
        *s = Sink::new();
        events
    })
}

pub fn tick(t: f64) {
    if on() {
        SINK.with_borrow_mut(|s| s.tick(t));
    }
}

#[inline]
pub fn emit(car: usize, what: What) {
    if on() {
        SINK.with_borrow_mut(|s| s.push(car, what));
    }
}

#[inline]
pub fn level(car: usize, slot: Slot, now: Option<(u64, What)>) {
    if on() {
        SINK.with_borrow_mut(|s| s.level(car, slot, now));
    }
}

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

pub fn key(text: &str) -> u64 {
    text.bytes().fold(0xCBF2_9CE4_8422_2325, |h, b| (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01B3))
}

pub fn walls(car: usize, contacts: &[Contact], walls: &WallMap, velocity: Vec3) {
    if on() && !contacts.is_empty() {
        let deepest = contacts.iter().max_by(|a, b| a.depth.total_cmp(&b.depth)).expect("not empty");
        SINK.with_borrow_mut(|s| {
            let kind = wall_kind(walls, deepest, &mut s.ids);
            s.touch(car, kind, contacts, velocity);
        });
    }
}

fn wall_kind(walls: &WallMap, c: &Contact, ids: &mut Vec<u32>) -> &'static str {
    walls.near(c.point, 2.0, ids);
    let distance = |w: &apex_vehicle::contact::Wall| {
        let (dx, dy) = (w.b[0] - w.a[0], w.b[1] - w.a[1]);
        let len2 = dx * dx + dy * dy;
        let t = if len2 > 1e-12 { (((c.point.x - w.a[0]) * dx + (c.point.y - w.a[1]) * dy) / len2).clamp(0.0, 1.0) } else { 0.0 };
        (w.a[0] + dx * t - c.point.x).phypot(w.a[1] + dy * t - c.point.y)
    };
    ids.iter()
        .map(|&i| &walls.walls[i as usize])
        .min_by(|a, b| distance(a).total_cmp(&distance(b)))
        .map_or("barrier", crate::walls::kind_of)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Slot {
    RecoverBlocked,
}

impl Slot {
    const ALL: usize = 1;

    fn index(self) -> usize {
        self as usize
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum What {
    Recover { why: &'static str, heading: f64, speed: f64 },
    RecoverMove { dir: f64, why: &'static str, moved: f64, heading: f64 },
    RecoverBlocked { why: &'static str, heading: f64 },
    RecoverTurned { heading: f64, after: f64 },
    RecoverRedo { heading: f64 },
    RecoverGo { offset: f64, after: f64 },
    RecoverGiveUp { after: f64 },
    TurnedOver { speed: f64 },
    MarshalWait { why: &'static str },
    MarshalReset { s: f64, waited: f64 },
    Barrier { kind: &'static str, part: Part, speed: f64, closing: f64, angle: f64 },
    BarrierEnd { kind: &'static str, dur: f64, impulse: f64, peak: f64, deepest: f64, speed: f64, away: f64 },
    Lap { n: u32, time: f64, valid: bool },
    LapInvalid { s: f64, why: &'static str },
    Off { left: bool, beyond: f64 },
    OffEnd { dur: f64 },
    Spin { slip: f64, speed: f64 },
    SpinEnd { dur: f64, stopped: bool },
    Note(&'static str),
    Fault(Inject),
    Reset { s: f64 },
    Wetness(f64),
    Input { n: usize, keys: String },
    Invariant { name: &'static str, detail: String },
    End { slot: Slot, dur: f64 },
}

#[derive(Debug, Clone, PartialEq)]
pub struct Event {
    pub t: f64,
    pub car: u32,
    pub what: What,
}

impl Event {
    pub fn name(&self) -> &'static str {
        match &self.what {
            What::Recover { .. } => "recover",
            What::RecoverMove { .. } => "recover.move",
            What::RecoverBlocked { .. } => "recover.blocked",
            What::RecoverTurned { .. } => "recover.turned",
            What::RecoverRedo { .. } => "recover.redo",
            What::RecoverGo { .. } => "recover.go",
            What::RecoverGiveUp { .. } => "recover.giveup",
            What::TurnedOver { .. } => "turned_over",
            What::MarshalWait { .. } => "marshal.wait",
            What::MarshalReset { .. } => "marshal.reset",
            What::Barrier { .. } => "barrier",
            What::BarrierEnd { .. } => "barrier.end",
            What::Lap { .. } => "lap",
            What::LapInvalid { .. } => "lap.invalid",
            What::Off { .. } => "off",
            What::OffEnd { .. } => "off.end",
            What::Spin { .. } => "spin",
            What::SpinEnd { .. } => "spin.end",
            What::Note(_) | What::Fault(_) | What::Reset { .. } | What::Wetness(_) | What::Input { .. } => "note",
            What::Invariant { .. } => "invariant",
            What::End { slot, .. } => match slot {
                Slot::RecoverBlocked => "recover.blocked.end",
            },
        }
    }
}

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
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.car == u32::MAX {
            write!(f, "{:9.3} {:<4} {:<19} ", self.t, "--", self.name())?;
        } else {
            write!(f, "{:9.3} c{:<3} {:<19} ", self.t, self.car, self.name())?;
        }
        match &self.what {
            What::Recover { why, heading, speed } => write!(f, "why=\"{why}\" heading={heading:.0} speed={speed:.1}"),
            What::RecoverMove { dir, why, moved, heading } => write!(f, "ended_by=\"{why}\" moved={moved:.2} heading={heading:.0} next={}", if *dir > 0.0 { "forward" } else { "reverse" }),
            What::RecoverBlocked { why, heading } => write!(f, "why=\"{why}\" heading={heading:.0}"),
            What::RecoverTurned { heading, after } => write!(f, "heading={heading:.0} after={after:.2}"),
            What::RecoverRedo { heading } => write!(f, "heading={heading:.0}"),
            What::RecoverGo { offset, after } => write!(f, "offset={offset:.2} after={after:.2}"),
            What::RecoverGiveUp { after } => write!(f, "after={after:.2}"),
            What::TurnedOver { speed } => write!(f, "speed={speed:.1} why=\"upside down: off the pedals, waiting for the marshal\""),
            What::MarshalWait { why } => write!(f, "why=\"{why}\""),
            What::MarshalReset { s, waited } => write!(f, "s={s:.0} waited={waited:.2}"),
            What::Barrier { kind, part, speed, closing, angle } => write!(f, "kind={kind} part={} speed={speed:.1} closing={closing:.1} angle={angle:.0}", part_name(*part)),
            What::BarrierEnd { kind, dur, impulse, peak, deepest, speed, away } => {
                write!(f, "kind={kind} dur={dur:.3} impulse={impulse:.0} peak_kN={:.1} deepest_mm={:.0} speed={speed:.1} away={away:.1}", peak / 1e3, deepest * 1e3)
            }
            What::Lap { n, time, valid } => write!(f, "n={n} time={time:.3} valid={valid}"),
            What::LapInvalid { s, why } => write!(f, "s={s:.0} why={why}"),
            What::Off { left, beyond } => write!(f, "side={} beyond={beyond:.2}", if *left { "left" } else { "right" }),
            What::OffEnd { dur } => write!(f, "dur={dur:.2}"),
            What::Spin { slip, speed } => write!(f, "slip={slip:.0} speed={speed:.1}"),
            What::SpinEnd { dur, stopped } => write!(f, "dur={dur:.2} {}", if *stopped { "stopped" } else { "caught" }),
            What::Note(text) => write!(f, "\"{text}\""),
            What::Fault(i) => write!(f, "\"fault injected: {i}\""),
            What::Reset { s } => write!(f, "\"reset at s={s:.1} m\""),
            What::Wetness(w) => write!(f, "\"wetness {w}\""),
            What::Input { n, keys } => write!(f, "\"input {n}: {keys}\""),
            What::Invariant { name, detail } => write!(f, "{name} \"{detail}\""),
            What::End { dur, .. } => write!(f, "dur={dur:.2}"),
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Episode {
    car: u32,
    kind: &'static str,
    since: f64,
    last: u64,
    last_t: f64,
    impulse: f64,
    peak: f64,
    deepest: f64,
    part: Part,
    speed: f64,
    away: f64,
}

#[derive(Debug, Clone, Copy, Default)]
struct Level {
    on: bool,
    key: u64,
    since: f64,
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
    ids: Vec<u32>,
}

impl Sink {
    const fn new() -> Self {
        Self { t: 0.0, dt: 1e-3, step: 0, events: Vec::new(), levels: Vec::new(), episodes: Vec::new(), ids: Vec::new() }
    }

    fn sized() -> Self {
        Self { events: Vec::with_capacity(1024), levels: Vec::with_capacity(4), episodes: Vec::with_capacity(8), ids: Vec::with_capacity(64), ..Self::new() }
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

    fn touch(&mut self, car: usize, kind: &'static str, contacts: &[Contact], velocity: Vec3) {
        let car = car as u32;
        let speed = velocity.length();
        let push: f64 = contacts.iter().map(|c| c.force_on_a.dot(c.normal).max(0.0)).sum();
        let deepest = contacts.iter().max_by(|a, b| a.depth.total_cmp(&b.depth)).expect("not empty");
        let (t, step, dt) = (self.t, self.step, self.dt);
        if let Some(e) = self.episodes.iter_mut().find(|e| e.car == car && e.kind == kind) {
            e.last = step;
            e.last_t = t;
            e.impulse += push * dt;
            if push > e.peak {
                e.peak = push;
                e.part = deepest.part_a;
            }
            e.deepest = e.deepest.max(deepest.depth);
            e.speed = speed;
            e.away = velocity.dot(deepest.normal);
            return;
        }
        let closing = contacts.iter().map(|c| c.closing_speed).fold(f64::NEG_INFINITY, f64::max);
        self.episodes.push(Episode { car, kind, since: t, last: step, last_t: t, impulse: push * dt, peak: push, deepest: deepest.depth, part: deepest.part_a, speed, away: velocity.dot(deepest.normal) });
        let angle = if speed > 0.1 { (closing / speed).clamp(-1.0, 1.0).pacos().to_degrees() } else { 90.0 };
        self.push(car as usize, What::Barrier { kind, part: deepest.part_a, speed, closing, angle });
    }

    fn end_episode(&mut self, e: Episode) {
        let end = e.last_t + self.dt;
        let dur = end - e.since;
        let what = What::BarrierEnd { kind: e.kind, dur, impulse: e.impulse, peak: e.peak, deepest: e.deepest, speed: e.speed, away: e.away };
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

const SLOTS: [Slot; Slot::ALL] = [Slot::RecoverBlocked];

#[cfg(test)]
mod tests {
    use super::*;

    fn contact(force: f64) -> Contact {
        Contact { point: Vec3::ZERO, normal: Vec3::X, depth: 0.01, force_on_a: Vec3::X * force, part_a: Part::Wheel(1), part_b: Part::Tub, closing_speed: 2.0 }
    }

    #[test]
    fn states_and_episodes_begin_and_end() {
        emit(0, What::Note("not traced"));
        start();
        let mut t = 0.0;
        for k in 0..2000 {
            t = f64::from(k) * 1e-3;
            tick(t);
            let blocked = (100..500).contains(&k) && k != 300;
            level(0, Slot::RecoverBlocked, blocked.then_some((2, What::RecoverBlocked { why: "the edge", heading: 170.0 })));
            if (1000..1010).contains(&k) {
                SINK.with_borrow_mut(|s| s.touch(0, "guard rail", &[contact(1000.0)], Vec3::X * 10.0));
            }
        }
        let events = finish();
        assert!(!on());
        let names: Vec<&str> = events.iter().map(Event::name).collect();
        assert_eq!(names, ["recover.blocked", "recover.blocked.end", "barrier", "barrier.end"], "{events:#?}");
        assert!((events[1].t - 0.5).abs() < 1e-9 && matches!(events[1].what, What::End { dur, .. } if (dur - 0.4).abs() < 1e-9));
        match events[3].what {
            What::BarrierEnd { impulse, dur, peak, .. } => {
                assert!((impulse - 10.0).abs() < 1e-6 && (dur - 0.01).abs() < 1e-9 && peak == 1000.0, "{:?}", events[3]);
            }
            ref w => panic!("{w:?}"),
        }
        assert!(t > 1.9);
        assert!(events.windows(2).all(|w| w[0].t <= w[1].t));
        println!("{}", events.iter().map(|e| e.to_string()).collect::<Vec<_>>().join("\n"));
    }
}
