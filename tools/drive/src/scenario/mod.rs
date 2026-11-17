//! Named, deterministic headless scenarios (`drive scenario`): a few cars
//! set up for one situation (a pass on a straight, a standing start, a
//! car into a barrier, two cars side by side touching, a spin), run for a
//! time limit with the event trace on (`trace.rs`), and checked.
//!
//! Scenarios are defined in code ([`list`]), each with its checks right
//! next to it: a setup places cars, picks their robots and may script car
//! 0's first seconds, which a data file could only describe with a little
//! language of its own; the checks are predicates over the run. Their
//! numbers are parameters with defaults ([`Param`]) that `--set key=value`
//! overrides, as are the contact constants (`contact.*`) and every robot's
//! driver (`driver.gap`, `driver.wander`, `driver.mistakes`).
//!
//! Scenarios can also be written as data ([`spec`], APE-333): a TOML file
//! in `data/scenarios/` gives the car and track, where it starts, a
//! timeline of inputs, the weather, and named assertions over the run's
//! telemetry, each with the kind of truth its band stands for. They run
//! through the same runner, trace and evidence as the scenarios in code.
//!
//! A run is deterministic: the same scenario, seed and parameters give
//! the same trace to the byte, on one thread or many. The seed changes
//! what each scenario says it changes (a gap, an angle, the grid's order);
//! seed 1 is the scenario as described.

pub mod list;
pub mod runner;
pub mod spec;
pub mod world;

use crate::autopilot::{Driver, Plan, Traffic};
use crate::trace::{self, Event, What};
use apex_track::{Track, TrackLibrary};
use apex_vehicle::contact::{ContactParams, WallMap};
use apex_vehicle::{Car, CarDefinition, GRAVITY};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::Instant;
use world::{Setup, World};

pub type AnyResult<T> = Result<T, Box<dyn std::error::Error + Send + Sync>>;

/// The car every scenario runs (the robots' reference car).
pub const CAR: &str = "cars/ff1600_placeholder.toml";

/// A track and car, its barriers and the racing robot's plan there:
/// loaded and planned once per process, whichever scenarios share it.
#[derive(Debug)]
pub struct Site {
    pub track: Arc<Track>,
    pub walls: Option<Arc<WallMap>>,
    pub def: CarDefinition,
    /// The reference robot's plan (`Plan::racing`, as `drive lap`'s).
    pub plan: Arc<Plan>,
    /// The data directory and the track file, relative to it.
    data: PathBuf,
    file: String,
    /// The track under other weather, loaded when first asked for:
    /// (wetness's bits, the track).
    wet: Mutex<Vec<(u64, Arc<Track>)>>,
}

type SiteCell = Arc<OnceLock<Result<Arc<Site>, String>>>;

impl Site {
    /// The site of library track `track_id` (under `data`; or a track file
    /// relative to it, `scenarios/tracks/skidpad.toml`) with the car `car`,
    /// from the process's cache (the first asker loads and plans; others
    /// asking meanwhile wait for it).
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

    /// The track with `wetness` (0 dry .. 1 wet) on it: the site's own when
    /// that is its wetness, else loaded once and kept.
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

    /// The reference robot's line's heading at `s` [m], from the
    /// centreline's [rad] (left positive).
    pub fn line_yaw(&self, s: f64) -> f64 {
        let i = self.track.station_index(s.rem_euclid(self.track.length()));
        let (t, st) = (self.plan.line.tangents[i], self.track.stations()[i]);
        (st.tangent.x * t.y - st.tangent.y * t.x).atan2(st.tangent.x * t.x + st.tangent.y * t.y)
    }

    /// The kerbs in lap order, each side's run of kerbed stations one
    /// (a run across the line counted where it begins).
    pub fn kerbs(&self) -> Vec<KerbRun> {
        let st = self.track.stations();
        let flags = self.track.kerbs();
        let n = st.len();
        let ds = self.ds();
        let mut out = Vec::new();
        for (side, sign) in [(0usize, -1.0), (1usize, 1.0)] {
            let on = |i: usize| flags[i % n][side];
            // Start where there is none, so no run is cut in two at station 0.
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

    /// A car on this track (at the origin until placed): tires and brakes
    /// `warm` (as after an out-lap), else at the air's temperature, as
    /// `drive lap` starts them.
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

    /// Stations per metre along the lap.
    fn ds(&self) -> f64 {
        self.track.length() / self.track.stations().len() as f64
    }

    /// The reference robot's line at `s` [m]: its offset from the
    /// centreline [m] and its planned speed [m/s].
    pub fn line_at(&self, s: f64) -> (f64, f64) {
        let u = s.rem_euclid(self.track.length()) / self.ds();
        (interp(&self.plan.line.offsets, u), self.plan.speed_at(u, None).0)
    }

    /// The straights of the reference line, longest first: (where each
    /// begins [m], its length [m]), where the line bends less than 1/400 m.
    pub fn straights(&self) -> Vec<(f64, f64)> {
        let k = &self.plan.line.curvature;
        let n = k.len();
        let ds = self.ds();
        let straight = |i: usize| k[i % n].abs() < 1.0 / 400.0;
        // Start from a bend so no straight is cut in two at station 0.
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

    /// The bends of the centreline in lap order from the line: (where
    /// each is tightest [m], its curvature there [1/m]), each a stretch
    /// tighter than 1/150 m, two stretches less than 40 m apart one bend.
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

/// A kerb along one side of the lap.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct KerbRun {
    /// Where it begins along the lap [m], and its length [m].
    pub from: f64,
    pub length: f64,
    /// Its side: +1 left, -1 right.
    pub side: f64,
}

/// Linear interpolation in a closed per-station sequence at fractional
/// station `u`.
fn interp(v: &[f64], u: f64) -> f64 {
    let n = v.len();
    let u = u.rem_euclid(n as f64);
    let i = u.floor();
    let f = u - i;
    let i = i as usize % n;
    v[i] * (1.0 - f) + v[(i + 1) % n] * f
}

/// A scenario's number: its key, default and what it is.
#[derive(Debug, Clone, Copy)]
pub struct Param {
    pub key: &'static str,
    pub default: f64,
    pub about: &'static str,
}

/// Parameters of a run: the scenario's defaults, with `--set` over them.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Params {
    values: Vec<(String, f64)>,
    /// The keys `--set` changed.
    pub set: Vec<String>,
    /// A fault put into car 0 before a step (`--inject`, APE-334).
    pub inject: Option<apex_vehicle::invariants::Inject>,
}

/// Keys every scenario takes: the contact constants and the robots'
/// drivers (`--set contact.stiffness=2e6`).
pub const COMMON: [(&str, &str); 11] = [
    ("contact.stiffness", "car-to-car spring per capsule pair [N/m] (4e6)"),
    ("contact.damping", "car-to-car damping [N s/m] (4e3)"),
    ("contact.friction", "car-to-car sliding friction (0.5)"),
    ("contact.slip_speed", "friction is full above this sliding speed [m/s] (0.3)"),
    ("contact.max_force", "one pair's force cap [N] (1e6)"),
    ("contact.unload", "body spring's share as the overlap shrinks (0.05)"),
    ("contact.wheel_stiffness", "a wheel's own stiffness [N/m] (2e6)"),
    ("contact.wheel_unload", "a wheel spring's share as it unloads (0.4)"),
    ("driver.gap", "every robot's follow gap over the default (1: the reference robot; field drivers 0.7..1.3)"),
    ("driver.wander", "every robot's speed wander, a share (0: the reference robot)"),
    ("driver.mistakes", "every robot's chance of a late braking zone (0: the reference robot)"),
];

impl Params {
    /// `scenario`'s defaults with `set` (key, value) over them; a key the
    /// scenario does not take is ignored here (the runner checks that
    /// every key is taken by one of the scenarios it runs).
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
        Self { values, set: changed, inject: None }
    }

    /// The value of `key` (a scenario's own keys always have one).
    pub fn get(&self, key: &str) -> f64 {
        self.opt(key).unwrap_or_else(|| panic!("scenario parameter {key:?} has no value"))
    }

    /// Set `key` (not as a `--set` change).
    pub fn put(&mut self, key: &str, value: f64) {
        match self.values.iter_mut().find(|(k, _)| k == key) {
            Some(slot) => slot.1 = value,
            None => self.values.push((key.to_string(), value)),
        }
    }

    pub fn opt(&self, key: &str) -> Option<f64> {
        self.values.iter().find(|(k, _)| k == key).map(|(_, v)| *v)
    }

    /// `driver.*` on `d`.
    pub fn driver(&self, d: &mut Driver) {
        if let Some(v) = self.opt("driver.gap") {
            d.gap = v;
        }
        if let Some(v) = self.opt("driver.wander") {
            d.wander = v;
        }
        if let Some(v) = self.opt("driver.mistakes") {
            d.mistakes = v;
        }
    }

    /// `contact.*` over `p`.
    pub fn contact(&self, mut p: ContactParams) -> ContactParams {
        let set = |key: &str, x: &mut f64| {
            if let Some(v) = self.opt(key) {
                *x = v;
            }
        };
        set("contact.stiffness", &mut p.stiffness);
        set("contact.damping", &mut p.damping);
        set("contact.friction", &mut p.friction);
        set("contact.slip_speed", &mut p.slip_speed);
        set("contact.max_force", &mut p.max_force);
        set("contact.unload", &mut p.unload);
        set("contact.wheel_stiffness", &mut p.wheel_stiffness);
        set("contact.wheel_unload", &mut p.wheel_unload);
        p
    }

    /// "key=value" for each key `--set` changed.
    pub fn changed(&self) -> String {
        self.set.iter().map(|k| format!("{k}={}", self.get(k))).collect::<Vec<_>>().join(" ")
    }
}

/// A pass/fail check on a run: Ok(what it found) or Err(what was wrong).
pub struct Check {
    pub name: &'static str,
    pub test: fn(&Run) -> Result<String, String>,
}

/// A named situation, its time limit, checks and what its seed changes.
/// One written as data ([`spec`]) has `spec`, and its set-up, watch and
/// checks come from there instead.
pub struct Scenario {
    pub name: &'static str,
    pub about: &'static str,
    /// What a seed other than 1 changes.
    pub seeds: &'static str,
    /// Library track id.
    pub track: &'static str,
    /// Its parameters; `limit` (the time limit [s]) among them.
    pub params: &'static [Param],
    /// The cars before the start, for this seed.
    pub setup: fn(&Arc<Site>, &Params, u64) -> AnyResult<Setup>,
    /// After each step: marks what happened; true ends the run early.
    pub watch: fn(&mut World) -> bool,
    pub checks: &'static [Check],
    /// The run's key numbers for the table.
    pub numbers: fn(&Run) -> String,
    /// The data file it was read from (None: defined in code).
    pub spec: Option<&'static spec::Loaded>,
}

impl std::fmt::Debug for Scenario {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Scenario({})", self.name)
    }
}

/// A car as a run left it.
#[derive(Debug, Clone)]
pub struct CarEnd {
    pub number: u32,
    pub at: Traffic,
    /// Distance covered along the lap [m], and where it is counted from
    /// the line (see `World::lap_position`).
    pub progress: f64,
    pub lap_position: f64,
    pub speed: f64,
    pub upright: bool,
    pub on_track: bool,
    pub rescues: u32,
}

/// One scenario run with one seed.
pub struct Run {
    pub scenario: &'static Scenario,
    pub seed: u64,
    pub params: Params,
    /// Simulated [s], and wall time [s].
    pub t: f64,
    pub wall: f64,
    pub events: Vec<Event>,
    pub marks: Vec<(f64, &'static str)>,
    pub values: Vec<(&'static str, f64)>,
    pub passes: Vec<(f64, usize, usize)>,
    pub cars: Vec<CarEnd>,
    /// The cars at the start, one line each, for the trace's header.
    pub roster: Vec<String>,
    /// Each check: its name, passed, what it found.
    pub verdicts: Vec<(&'static str, bool, String)>,
    /// What a spec's assertions measured, judged against their bands.
    pub metrics: Vec<apex_evidence::Metric>,
    /// Car 0's telemetry ([`spec::Telemetry`]), for a spec.
    pub telemetry: Option<spec::Telemetry>,
    /// A short trace of where the run went wrong, for a spec (APE-335): the
    /// seconds before a broken invariant, or where a repeat parted.
    pub min_trace: Option<String>,
    /// The first physical invariant a car broke (APE-334).
    pub breach: Option<world::Breach>,
    /// The run could not be set up, or panicked.
    pub error: Option<String>,
}

impl Run {
    /// A run not yet run.
    pub fn new(scenario: &'static Scenario, seed: u64, params: Params) -> Self {
        Run { scenario, seed, params, t: 0.0, wall: 0.0, events: Vec::new(), marks: Vec::new(), values: Vec::new(), passes: Vec::new(), cars: Vec::new(), roster: Vec::new(), verdicts: Vec::new(), metrics: Vec::new(), telemetry: None, min_trace: None, breach: None, error: None }
    }

    pub fn passed(&self) -> bool {
        self.error.is_none() && self.verdicts.iter().all(|v| v.1)
    }

    pub fn value(&self, name: &str) -> Option<f64> {
        self.values.iter().find(|v| v.0 == name).map(|v| v.1)
    }

    pub fn mark(&self, what: &str) -> Option<f64> {
        self.marks.iter().find(|m| m.1 == what).map(|m| m.0)
    }

    /// The events named `name` ("contact.end", "room", ...).
    pub fn named<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a Event> + 'a {
        self.events.iter().filter(move |e| e.name() == name)
    }

    /// Car-to-car contact episodes as they ended: (time, car, other car,
    /// duration [s], impulse [N s], peak [N]).
    pub fn contacts(&self) -> Vec<(f64, u32, u32, f64, f64, f64)> {
        self.events
            .iter()
            .filter_map(|e| match e.what {
                What::ContactEnd { other, dur, impulse, peak, .. } => Some((e.t, e.car, other, dur, impulse, peak)),
                _ => None,
            })
            .collect()
    }

    /// The largest impulse of any contact or barrier episode [N s].
    pub fn max_impulse(&self) -> f64 {
        self.events
            .iter()
            .filter_map(|e| match e.what {
                What::ContactEnd { impulse, .. } | What::BarrierEnd { impulse, .. } => Some(impulse),
                _ => None,
            })
            .fold(0.0, f64::max)
    }
}

/// Run `scenario` with `seed` and `params` on this thread, the trace on;
/// the track and car from `data`.
pub fn run(scenario: &'static Scenario, seed: u64, params: Params, data: &Path) -> Run {
    if let Some(loaded) = scenario.spec {
        return spec::run(scenario, loaded, seed, params, data);
    }
    let wall = Instant::now();
    let mut run = Run::new(scenario, seed, params);
    let setup = Site::get(data, scenario.track, CAR).and_then(|site| (scenario.setup)(&site, &run.params, seed));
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
    run.values = w.values.clone();
    run.passes = w.passes.clone();
    run.cars = car_ends(&w);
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

/// The check every run gets (APE-334): every car's physical invariants
/// held at every step.
pub fn invariants_verdict(run: &Run) -> (&'static str, bool, String) {
    match &run.breach {
        None => (INVARIANTS_CHECK, true, "every car, every step".into()),
        Some(b) => (INVARIANTS_CHECK, false, format!("{b}; state: {}", b.state)),
    }
}

/// Its name.
pub const INVARIANTS_CHECK: &str = "invariants hold";

/// Every car as `w` left it.
fn car_ends(w: &World) -> Vec<CarEnd> {
    (0..w.len())
        .map(|k| {
            let at = w.at(k);
            let st = w.track().stations()[w.track().station_index(at.s)];
            CarEnd {
                number: if k == 0 { w.field.focus_number.max(1) } else { w.field.rivals[k - 1].number },
                at,
                progress: w.progress(k),
                lap_position: w.lap_position(k),
                speed: w.car(k).velocity.length(),
                upright: w.upright(k),
                on_track: at.offset.abs() < st.half_width + 0.5,
                rescues: w.rescues(k),
            }
        })
        .collect()
}

/// The cars at the start: index, number, who drives, where.
fn roster(w: &World) -> Vec<String> {
    (0..w.len())
        .map(|k| {
            let (pilot, number) = if k == 0 { (&w.pilot, w.field.focus_number.max(1)) } else { (&w.field.rivals[k - 1].pilot, w.field.rivals[k - 1].number) };
            let pace = pilot.plan().map_or(0.0, |p| p.grip.lateral / GRAVITY);
            let d = pilot.driver;
            let at = w.at(k);
            let script = if k == 0 && w.scripted { ", scripted at first" } else { "" };
            format!(
                "c{k} #{number}: robot at {pace:.3} g (gap {:.2}, wander {:.3}, mistakes {:.3}){script}; s={:.1} m, {:.2} m across, {:.1} m/s",
                d.gap, d.wander, d.mistakes, at.s, at.offset, w.car(k).velocity.length()
            )
        })
        .collect()
}

/// Where traces go: `out/scenario`.
pub fn default_out() -> PathBuf {
    PathBuf::from("out/scenario")
}

/// The data directory the tools run with.
pub fn default_data() -> PathBuf {
    PathBuf::from("data")
}

/// The scenario called `name`: in code, or a spec in `data`'s
/// `scenarios/`.
pub fn find_in(data: &Path, name: &str) -> Result<&'static Scenario, String> {
    if let Some(s) = list::ALL.iter().find(|s| s.name == name) {
        return Ok(s);
    }
    spec::all(data)?.iter().copied().find(|s| s.name == name).ok_or_else(|| format!("no scenario {name:?} (`drive scenario list` lists them)"))
}

/// Every quick scenario: those in code, then the quick specs in `data`'s
/// `scenarios/` (`drive scenario all`).
pub fn all_in(data: &Path) -> Result<Vec<&'static Scenario>, String> {
    let mut v: Vec<&'static Scenario> = list::ALL.iter().collect();
    v.extend(spec::all(data)?.iter().copied().filter(|s| s.spec.is_some_and(|l| l.spec.suite == "quick")));
    Ok(v)
}

/// The long-run suite (APE-335): the specs with `suite = "long"`
/// (`drive scenario long`).
pub fn long_in(data: &Path) -> Result<Vec<&'static Scenario>, String> {
    Ok(spec::all(data)?.iter().copied().filter(|s| s.spec.is_some_and(|l| l.spec.suite == "long")).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn data() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    /// Run `name` with `seed` and assert every check passed.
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

    /// A car into Zandvoort's tightest bend's barrier (the Hans Ernst
    /// chicane's tyre wall) at 25 m/s: hit, off it within half a second,
    /// most of its speed gone, upright.
    #[test]
    fn barrier_hit_25_passes() {
        let r = passes("barrier_hit_25", 1);
        assert_eq!(r.named("barrier").count(), 1, "one hit");
    }

    /// Two cars side by side, one swerving into the other: they touch,
    /// briefly, at most twice, and both race on.
    ///
    /// Seed 2. The check is seed-sensitive: on Apex Park 3-4 of 12 seeds
    /// passed (APE-252, APE-277); on Zandvoort's main straight, 300 m in
    /// (APE-314), 9 of 12 do (seeds 3, 6 and 11 graze a third time).
    #[test]
    fn side_contact_passes() {
        let r = passes("side_contact", 2);
        assert!(r.named("contact").count() >= 1);
    }

    /// The trace only reads: the same run with it on and off ends with
    /// every car in the same state to the bit; and the same run twice
    /// gives the same trace to the byte.
    #[test]
    fn tracing_changes_nothing_and_repeats() {
        let sc = find_in(&data(), "side_contact").expect("a scenario");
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
            (w.focus.state_digest(), w.field.digest(), events.len())
        };
        let (on, off) = (digests(true), digests(false));
        assert!(on.2 > 0, "nothing traced");
        assert_eq!((on.0, on.1), (off.0, off.1), "tracing changed the cars");
        let a = runner::trace_text(&run(sc, 2, params.clone(), &data()));
        let b = runner::trace_text(&run(sc, 2, params, &data()));
        let strip = |t: &str| t.lines().filter(|l| !l.starts_with("# end at")).collect::<Vec<_>>().join("\n");
        assert_eq!(strip(&a), strip(&b));
    }

    /// Every car's invariants are checked every step (APE-334): a fault
    /// put into car 0 before step 1500 ends the run there, failing
    /// "invariants hold" with the step, what broke and the car's state.
    #[test]
    fn a_broken_invariant_ends_the_run_where_it_happens() {
        use apex_vehicle::invariants::Inject;
        for (fault, invariant) in [("nan", "state.finite"), ("spin", "spin.bound")] {
            let sc = find_in(&data(), "side_contact").expect("a scenario");
            let mut params = Params::of(sc, &[]);
            params.inject = Some(Inject::parse(&format!("{fault}@1500")).unwrap());
            let r = run(sc, 1, params, &data());
            let b = r.breach.clone().expect("caught");
            assert_eq!((b.car, b.step, b.invariant), (0, 1500, invariant));
            assert!((r.t - 1.5).abs() < 1e-9, "the run ended at {}", r.t);
            let v = r.verdicts.iter().find(|v| v.0 == INVARIANTS_CHECK).expect("the check");
            assert!(!v.1 && v.2.contains("step 1500") && v.2.contains("state: pos ("), "{}", v.2);
            assert!(runner::trace_text(&r).contains(&format!("invariant           {invariant}")));
        }
    }

    /// `--set` reaches the run: contact stiffness and a scenario number.
    #[test]
    fn set_overrides_defaults() {
        let sc = find_in(&data(), "side_contact").expect("a scenario");
        let p = Params::of(sc, &[("contact.stiffness".into(), 2e6), ("speed".into(), 25.0), ("slow_g".into(), 1.0)]);
        assert_eq!(p.get("speed"), 25.0);
        assert_eq!(p.contact(ContactParams::default()).stiffness, 2e6);
        // A key this scenario does not take is left out.
        assert!(p.opt("slow_g").is_none());
        assert_eq!(p.changed(), "contact.stiffness=2000000 speed=25");
        assert!(runner::check_set(&[sc], &[("nonsense".into(), 1.0)]).is_err());
    }
}
