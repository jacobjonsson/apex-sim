use apex_core::fmath::PortableMath;
pub mod campaign;
pub mod list;
pub mod runner;
pub mod spec;
pub mod world;

use crate::autopilot::{OnTrack, Plan};
use crate::trace::{self, Event, What};
use apex_track::{Track, TrackLibrary};
use apex_vehicle::contact::{ContactParams, WallMap};
use apex_vehicle::{Car, CarDefinition, GRAVITY};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Instant;
use world::{Setup, World};

pub type AnyResult<T> = Result<T, Box<dyn std::error::Error + Send + Sync>>;

pub const CAR: &str = "cars/ff1600_placeholder.toml";

#[derive(Debug)]
pub struct Site {
    pub track: Arc<Track>,
    pub walls: Option<Arc<WallMap>>,
    pub def: CarDefinition,
    pub plan: Arc<Plan>,
    data: PathBuf,
    file: String,
    wet: Mutex<Vec<(u64, Arc<Track>)>>,
}

type SiteCell = Arc<OnceLock<Result<Arc<Site>, String>>>;

impl Site {
    pub fn get(data: &Path, track_id: &str, car: &str) -> AnyResult<Arc<Site>> {
        static SITES: Mutex<Vec<(String, SiteCell)>> = Mutex::new(Vec::new());
        let key = format!("{} {track_id} {car}", data.display());
        let cell = {
            let mut sites = SITES.lock().unwrap_or_else(|e| e.into_inner());
            match sites.iter().find(|(k, _)| *k == key) {
                Some((_, c)) => Arc::clone(c),
                None => {
                    let c = SiteCell::default();
                    sites.push((key, Arc::clone(&c)));
                    c
                }
            }
        };
        cell.get_or_init(|| Self::load(data, track_id, car).map(Arc::new).map_err(|e| e.to_string())).clone().map_err(Into::into)
    }

    fn load(data: &Path, track_id: &str, car: &str) -> AnyResult<Site> {
        let file = if track_id.ends_with(".toml") {
            track_id.to_string()
        } else {
            let lib = TrackLibrary::load(data)?;
            lib.tracks.iter().find(|t| t.id == track_id).ok_or_else(|| format!("no track {track_id:?} in the library"))?.file.clone()
        };
        let track = Arc::new(Track::load(data, &file)?);
        let walls = Some(Arc::new(crate::walls::of_track(data, &file, &track)?));
        let def = CarDefinition::load(data, car)?;
        let plan = Arc::new(Plan::racing(&track, &def));
        Ok(Site { track, walls, def, plan, data: data.to_path_buf(), file, wet: Mutex::new(Vec::new()) })
    }

    pub fn track_at(&self, wetness: f64) -> AnyResult<Arc<Track>> {
        let wetness = wetness.clamp(0.0, 1.0);
        if wetness == self.track.conditions().wetness {
            return Ok(Arc::clone(&self.track));
        }
        let mut wet = self.wet.lock().unwrap_or_else(|e| e.into_inner());
        if let Some((_, t)) = wet.iter().find(|(w, _)| *w == wetness.to_bits()) {
            return Ok(Arc::clone(t));
        }
        let mut t = Track::load(&self.data, &self.file)?;
        t.set_wetness(wetness);
        let t = Arc::new(t);
        wet.push((wetness.to_bits(), Arc::clone(&t)));
        Ok(t)
    }

    pub fn line_yaw(&self, s: f64) -> f64 {
        let i = self.track.station_index(s.rem_euclid(self.track.length()));
        let (t, st) = (self.plan.line.tangents[i], self.track.stations()[i]);
        (st.tangent.x * t.y - st.tangent.y * t.x).patan2(st.tangent.x * t.x + st.tangent.y * t.y)
    }

    pub fn kerbs(&self) -> Vec<KerbRun> {
        let st = self.track.stations();
        let flags = self.track.kerbs();
        let n = st.len();
        let ds = self.ds();
        let mut out = Vec::new();
        for (side, sign) in [(0usize, -1.0), (1usize, 1.0)] {
            let on = |i: usize| flags[i % n][side];
            let Some(first) = (0..n).find(|&i| !on(i)) else { continue };
            let mut i = first;
            while i < first + n {
                if on(i) {
                    let from = i;
                    while i < first + n && on(i) {
                        i += 1;
                    }
                    out.push(KerbRun { from: (from % n) as f64 * ds, length: (i - from) as f64 * ds, side: sign });
                } else {
                    i += 1;
                }
            }
        }
        out.sort_by(|a, b| a.from.total_cmp(&b.from));
        out
    }

    pub fn new_car(&self, warm: bool) -> Car {
        let mut car = Car::new(self.def.clone());
        car.set_surface(self.track.clone());
        let air = apex_tire::Ambient::default();
        car.set_ambient(air);
        if !warm {
            car.set_tire_temperatures(air.air);
            car.set_brake_temperatures(air.air);
        }
        car
    }

    fn ds(&self) -> f64 {
        self.track.length() / self.track.stations().len() as f64
    }

    pub fn line_at(&self, s: f64) -> (f64, f64) {
        let u = s.rem_euclid(self.track.length()) / self.ds();
        (interp(&self.plan.line.offsets, u), self.plan.speed_at(u, None).0)
    }

    pub fn straights(&self) -> Vec<(f64, f64)> {
        let k = &self.plan.line.curvature;
        let n = k.len();
        let ds = self.ds();
        let straight = |i: usize| k[i % n].abs() < 1.0 / 400.0;
        let Some(first) = (0..n).find(|&i| !straight(i)) else { return vec![(0.0, self.track.length())] };
        let mut out = Vec::new();
        let mut i = first;
        while i < first + n {
            if straight(i) {
                let from = i;
                while i < first + n && straight(i) {
                    i += 1;
                }
                out.push(((from % n) as f64 * ds, (i - from) as f64 * ds));
            } else {
                i += 1;
            }
        }
        out.sort_by(|a, b| b.1.total_cmp(&a.1));
        out
    }

    pub fn corners(&self) -> Vec<(f64, f64)> {
        let st = self.track.stations();
        let ds = self.ds();
        let tight = |i: usize| st[i].curvature.abs() > 1.0 / 150.0;
        let gap = (40.0 / ds).ceil() as usize;
        let mut out: Vec<(usize, f64)> = Vec::new();
        let mut last_tight: Option<usize> = None;
        for (i, station) in st.iter().enumerate() {
            if !tight(i) {
                continue;
            }
            match (out.last_mut(), last_tight) {
                (Some(c), Some(l)) if i - l <= gap => {
                    if station.curvature.abs() > c.1.abs() {
                        *c = (i, station.curvature);
                    }
                }
                _ => out.push((i, station.curvature)),
            }
            last_tight = Some(i);
        }
        out.into_iter().map(|(i, k)| (st[i].s, k)).collect()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KerbRun {
    pub from: f64,
    pub length: f64,
    pub side: f64,
}

fn interp(v: &[f64], u: f64) -> f64 {
    let n = v.len();
    let u = u.rem_euclid(n as f64);
    let i = u.floor();
    let f = u - i;
    let i = i as usize % n;
    v[i] * (1.0 - f) + v[(i + 1) % n] * f
}

#[derive(Debug, Clone, Copy)]
pub struct Param {
    pub key: &'static str,
    pub default: f64,
    pub about: &'static str,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Params {
    values: Vec<(String, f64)>,
    pub set: Vec<String>,
    pub inject: Option<apex_vehicle::invariants::Inject>,
    pub car: Option<String>,
}

pub const COMMON: [(&str, &str); 4] = [
    ("contact.slip_speed", "friction is full above this sliding speed [m/s] (0.3)"),
    ("contact.max_force", "one capsule's force cap [N] (1e6)"),
    ("contact.wheel_stiffness", "a wheel's own stiffness [N/m] (2e6)"),
    ("contact.wheel_unload", "a wheel spring's share as it unloads (0.4)"),
];

impl Params {
    pub fn of(scenario: &Scenario, set: &[(String, f64)]) -> Self {
        let mut values: Vec<(String, f64)> = scenario.params.iter().map(|p| (p.key.to_string(), p.default)).collect();
        let mut changed = Vec::new();
        for (k, v) in set {
            let takes = scenario.params.iter().any(|p| p.key == k) || COMMON.iter().any(|c| c.0 == k);
            if !takes {
                continue;
            }
            match values.iter_mut().find(|(key, _)| key == k) {
                Some(slot) => slot.1 = *v,
                None => values.push((k.clone(), *v)),
            }
            changed.push(k.clone());
        }
        Self { values, set: changed, inject: None, car: None }
    }

    pub fn with_car(self, car: Option<&str>) -> Self {
        Self { car: car.map(str::to_string), ..self }
    }

    pub fn car_or<'a>(&'a self, file: &'a str) -> &'a str {
        self.car.as_deref().unwrap_or(file)
    }

    pub fn get(&self, key: &str) -> f64 {
        self.opt(key).unwrap_or_else(|| panic!("scenario parameter {key:?} has no value"))
    }


    pub fn opt(&self, key: &str) -> Option<f64> {
        self.values.iter().find(|(k, _)| k == key).map(|(_, v)| *v)
    }

    pub fn contact(&self, mut p: ContactParams) -> ContactParams {
        let set = |key: &str, x: &mut f64| {
            if let Some(v) = self.opt(key) {
                *x = v;
            }
        };
        set("contact.slip_speed", &mut p.slip_speed);
        set("contact.max_force", &mut p.max_force);
        set("contact.wheel_stiffness", &mut p.wheel_stiffness);
        set("contact.wheel_unload", &mut p.wheel_unload);
        p
    }

    pub fn changed(&self) -> String {
        self.set.iter().map(|k| format!("{k}={}", self.get(k))).collect::<Vec<_>>().join(" ")
    }
}

pub struct Check {
    pub name: &'static str,
    pub test: fn(&Run) -> Result<String, String>,
}

pub struct Scenario {
    pub name: &'static str,
    pub about: &'static str,
    pub seeds: &'static str,
    pub track: &'static str,
    pub params: &'static [Param],
    pub setup: fn(&Arc<Site>, &Params, u64) -> AnyResult<Setup>,
    pub watch: fn(&mut World) -> bool,
    pub checks: &'static [Check],
    pub numbers: fn(&Run) -> String,
    pub spec: Option<&'static spec::Loaded>,
}

impl std::fmt::Debug for Scenario {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Scenario({})", self.name)
    }
}

#[derive(Debug, Clone)]
pub struct CarEnd {
    pub at: OnTrack,
    pub progress: f64,
    pub speed: f64,
    pub upright: bool,
    pub on_track: bool,
    pub rescues: u32,
}

pub struct Run {
    pub scenario: &'static Scenario,
    pub seed: u64,
    pub params: Params,
    pub t: f64,
    pub wall: f64,
    pub events: Vec<Event>,
    pub marks: Vec<(f64, &'static str)>,
    pub end: Option<CarEnd>,
    pub roster: Vec<String>,
    pub verdicts: Vec<(&'static str, bool, String)>,
    pub metrics: Vec<apex_evidence::Metric>,
    pub telemetry: Option<spec::Telemetry>,
    pub min_trace: Option<String>,
    pub breach: Option<world::Breach>,
    pub error: Option<String>,
}

impl Run {
    pub fn new(scenario: &'static Scenario, seed: u64, params: Params) -> Self {
        Run { scenario, seed, params, t: 0.0, wall: 0.0, events: Vec::new(), marks: Vec::new(), end: None, roster: Vec::new(), verdicts: Vec::new(), metrics: Vec::new(), telemetry: None, min_trace: None, breach: None, error: None }
    }

    pub fn passed(&self) -> bool {
        self.error.is_none() && self.verdicts.iter().all(|v| v.1)
    }


    pub fn mark(&self, what: &str) -> Option<f64> {
        self.marks.iter().find(|m| m.1 == what).map(|m| m.0)
    }

    pub fn named<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a Event> + 'a {
        self.events.iter().filter(move |e| e.name() == name)
    }

    pub fn max_impulse(&self) -> f64 {
        self.events
            .iter()
            .filter_map(|e| match e.what {
                What::BarrierEnd { impulse, .. } => Some(impulse),
                _ => None,
            })
            .fold(0.0, f64::max)
    }
}

pub fn run(scenario: &'static Scenario, seed: u64, params: Params, data: &Path) -> Run {
    if let Some(loaded) = scenario.spec {
        return spec::run(scenario, loaded, seed, params, data);
    }
    let wall = Instant::now();
    let mut run = Run::new(scenario, seed, params);
    let setup = Site::get(data, scenario.track, run.params.car_or(CAR)).and_then(|site| (scenario.setup)(&site, &run.params, seed));
    let setup = match setup {
        Ok(s) => s,
        Err(e) => {
            run.error = Some(format!("set-up: {e}"));
            return run;
        }
    };
    trace::start();
    let mut w = setup.start();
    run.roster = roster(&w);
    let limit = run.params.get("limit");
    let steps = (limit / world::DT).round() as u64;
    while w.steps < steps {
        w.step();
        if w.breach.is_some() || (scenario.watch)(&mut w) {
            break;
        }
    }
    run.events = trace::finish();
    run.t = w.t;
    run.marks = w.marks.clone();

    run.end = Some(car_end(&w));
    run.verdicts = scenario
        .checks
        .iter()
        .map(|c| match (c.test)(&run) {
            Ok(found) => (c.name, true, found),
            Err(wrong) => (c.name, false, wrong),
        })
        .collect();
    run.breach = w.breach.clone();
    run.verdicts.push(invariants_verdict(&run));
    run.wall = wall.elapsed().as_secs_f64();
    run
}

pub fn invariants_verdict(run: &Run) -> (&'static str, bool, String) {
    match &run.breach {
        None => (INVARIANTS_CHECK, true, "every step".into()),
        Some(b) => (INVARIANTS_CHECK, false, format!("{b}; state: {}", b.state)),
    }
}

pub const INVARIANTS_CHECK: &str = "invariants hold";

fn car_end(w: &World) -> CarEnd {
    let at = w.at();
    let st = w.track().stations()[w.track().station_index(at.s)];
    CarEnd {
        at,
        progress: w.progress(),

        speed: w.focus.state.velocity.length(),
        upright: w.upright(),
        on_track: at.offset.abs() < st.half_width + 0.5,
        rescues: w.rescues(),
    }
}

fn roster(w: &World) -> Vec<String> {
    let pace = w.pilot.plan().map_or(0.0, |p| p.grip.lateral / GRAVITY);
    let at = w.at();
    let script = if w.scripted { ", scripted at first" } else { "" };
    vec![format!("c0: robot at {pace:.3} g{script}; s={:.1} m, {:.2} m across, {:.1} m/s", at.s, at.offset, w.focus.state.velocity.length())]
}

pub fn default_out() -> PathBuf {
    PathBuf::from("out/scenario")
}

pub fn default_data() -> PathBuf {
    PathBuf::from("data")
}

pub fn find_in(data: &Path, name: &str) -> Result<&'static Scenario, String> {
    if let Some(s) = list::ALL.iter().find(|s| s.name == name) {
        return Ok(s);
    }
    spec::all(data)?.iter().copied().find(|s| s.name == name).ok_or_else(|| format!("no scenario {name:?} (`drive scenario list` lists them)"))
}

pub fn all_in(data: &Path) -> Result<Vec<&'static Scenario>, String> {
    let mut v: Vec<&'static Scenario> = list::ALL.iter().collect();
    v.extend(spec::all(data)?.iter().copied().filter(|s| s.spec.is_some_and(|l| l.spec.suite == "quick")));
    Ok(v)
}

pub fn long_in(data: &Path) -> Result<Vec<&'static Scenario>, String> {
    Ok(spec::all(data)?.iter().copied().filter(|s| s.spec.is_some_and(|l| l.spec.suite == "long")).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn data() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    fn passes(name: &str, seed: u64) -> Run {
        let sc = find_in(&data(), name).expect("a scenario");
        let r = run(sc, seed, Params::of(sc, &[]), &data());
        println!("{}", runner::trace_text(&r));
        assert!(r.error.is_none(), "{:?}", r.error);
        for (check, ok, what) in &r.verdicts {
            assert!(ok, "{name} seed {seed}: {check}: {what}");
        }
        r
    }

    #[test]
    fn barrier_hit_25_passes() {
        let r = passes("barrier_hit_25", 1);
        assert_eq!(r.named("barrier").count(), 1, "one hit");
    }

    #[test]
    fn spin_recovery_passes_on_its_slowest_seed() {
        let r = passes("spin_recovery", 6);
        assert_eq!(r.end.as_ref().map(|e| e.rescues), Some(0), "the robot recovered by itself");
    }

    #[test]
    fn tracing_changes_nothing_and_repeats() {
        let sc = find_in(&data(), "barrier_hit_25").expect("a scenario");
        let params = Params::of(sc, &[]);
        let site = Site::get(&data(), sc.track, CAR).unwrap();
        let digests = |traced: bool| {
            let setup = (sc.setup)(&site, &params, 1).unwrap();
            if traced {
                trace::start();
            }
            let mut w = setup.start();
            for _ in 0..3000 {
                w.step();
            }
            let events = if traced { trace::finish() } else { Vec::new() };
            (w.focus.state_digest(), events.len())
        };
        let (on, off) = (digests(true), digests(false));
        assert!(on.1 > 0, "nothing traced");
        assert_eq!(on.0, off.0, "tracing changed the car");
        let a = runner::trace_text(&run(sc, 2, params.clone(), &data()));
        let b = runner::trace_text(&run(sc, 2, params, &data()));
        let strip = |t: &str| t.lines().filter(|l| !l.starts_with("# end at")).collect::<Vec<_>>().join("\n");
        assert_eq!(strip(&a), strip(&b));
    }

    #[test]
    fn a_broken_invariant_ends_the_run_where_it_happens() {
        use apex_vehicle::invariants::Inject;
        for (fault, invariant) in [("nan", "state.finite"), ("spin", "spin.bound")] {
            let sc = find_in(&data(), "barrier_hit_25").expect("a scenario");
            let mut params = Params::of(sc, &[]);
            params.inject = Some(Inject::parse(&format!("{fault}@1500")).unwrap());
            let r = run(sc, 1, params, &data());
            let b = r.breach.clone().expect("caught");
            assert_eq!((b.step, b.invariant), (1500, invariant));
            assert!((r.t - 1.5).abs() < 1e-9, "the run ended at {}", r.t);
            let v = r.verdicts.iter().find(|v| v.0 == INVARIANTS_CHECK).expect("the check");
            assert!(!v.1 && v.2.contains("step 1500") && v.2.contains("state: pos ("), "{}", v.2);
            assert!(runner::trace_text(&r).contains(&format!("invariant           {invariant}")));
        }
    }

    #[test]
    fn a_steady_scenario_step_allocates_nothing() {
        use apex_core::phase::{self, Phase, PhaseTimes};
        use apex_platform::alloc_count;
        assert!(alloc_count::installed());
        let allocations = || alloc_count::this_thread().count;
        let sc = find_in(&data(), "barrier_hit_25").expect("a scenario");
        let params = Params::of(sc, &[]);
        let site = Site::get(&data(), sc.track, CAR).unwrap();
        let count = |w: &mut World, from: u64, to: u64| {
            while w.steps < from {
                w.step();
            }
            phase::record_on_this_thread(true);
            phase::count_allocations_with(Some(allocations));
            let mut times = PhaseTimes::new();
            let mut by_phase = [0u64; phase::COUNT];
            let mut at = [(0u64, 0u64); 8];
            let mut steps_allocating = 0;
            let before = allocations();
            while w.steps < to {
                let n = allocations();
                phase::begin_step();
                w.step();
                for (sum, n) in by_phase.iter_mut().zip(phase::end_step(&mut times)) {
                    *sum += n;
                }
                let n = allocations() - n;
                if n > 0 {
                    at[steps_allocating.min(7)] = (w.steps, n);
                    steps_allocating += 1;
                }
            }
            let made = allocations() - before;
            phase::record_on_this_thread(false);
            phase::count_allocations_with(None);
            let by: Vec<String> = Phase::ALL.iter().zip(by_phase).filter(|(_, n)| *n > 0).map(|(p, n)| format!("{} {n}", p.name())).collect();
            (made, format!("{}; at steps (step, allocations) {:?}", by.join(", "), &at[..steps_allocating.min(8)]))
        };

        trace::start();
        let mut w = Setup::new(&site, true, &params).start();
        let (made, by) = count(&mut w, 6000, 10_000);
        trace::finish();
        assert!(w.breach.is_none() && w.focus.body_velocity().x > 20.0, "the robot is lapping: {:?}", w.focus.body_velocity());
        assert_eq!(made, 0, "4000 lapping steps allocated {made} times: {by}");

        trace::start();
        let fast = Params::of(sc, &[("speed".into(), 28.0)]);
        let mut w = (sc.setup)(&site, &fast, 1).unwrap().start();
        let (made, by) = count(&mut w, 1, 6000);
        let hit = trace::finish();
        let trace: Vec<String> = hit.iter().map(Event::to_string).collect();
        assert!(w.breach.is_none());
        assert!(["barrier", "barrier.end", "spin"].iter().all(|n| hit.iter().any(|e| e.name() == *n)), "{}", trace.join("\n"));
        assert_eq!(made, 0, "6000 steps into the barrier allocated {made} times: {by}\n{}", trace.join("\n"));
    }

    #[test]
    fn set_overrides_defaults() {
        let sc = find_in(&data(), "barrier_hit_25").expect("a scenario");
        let p = Params::of(sc, &[("contact.wheel_stiffness".into(), 1e6), ("speed".into(), 20.0), ("slow_g".into(), 1.0)]);
        assert_eq!(p.get("speed"), 20.0);
        assert_eq!(p.contact(ContactParams::default()).wheel_stiffness, 1e6);
        assert!(p.opt("slow_g").is_none());
        assert_eq!(p.changed(), "contact.wheel_stiffness=1000000 speed=20");
        assert!(runner::check_set(&[sc], &[("nonsense".into(), 1.0)]).is_err());
    }
}
