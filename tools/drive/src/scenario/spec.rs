use apex_core::fmath::PortableMath;
use super::list::jitter;
use super::world::{Ctx, DT, Setup, World};
use super::{KerbRun, Param, Params, Run, Scenario, Site};
use crate::trace::{self, What};
use apex_evidence::{Metric, Source, SourceKind, Threshold};
use apex_track::{Material, Track};
use apex_vehicle::{Controls, GRAVITY};
use serde::Deserialize;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::Instant;

pub const DIR: &str = "scenarios";
pub const SUITES: [&str; 3] = ["quick", "long", "campaign"];

fn default_car() -> String {
    super::CAR.to_string()
}

fn one() -> f64 {
    1.0
}

fn yes() -> bool {
    true
}

fn air_c() -> f64 {
    20.0
}

fn road_c() -> f64 {
    25.0
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Spec {
    pub name: String,
    pub about: String,
    #[serde(default)]
    pub seeds: String,
    pub track: String,
    #[serde(default = "default_car")]
    pub car: String,
    pub limit: f64,
    #[serde(default = "quick")]
    pub suite: String,
    #[serde(default)]
    pub repeat: bool,
    #[serde(default = "one")]
    pub checkpoint_s: f64,
    #[serde(default)]
    pub marshal: bool,
    #[serde(default)]
    pub sample_hz: Option<f64>,
    #[serde(default)]
    pub conditions: Conditions,
    pub start: Start,
    #[serde(default, rename = "input")]
    pub inputs: Vec<Key>,
    #[serde(default)]
    pub stop: Option<Stop>,
    #[serde(default, rename = "assert")]
    pub asserts: Vec<Assert>,
}

fn quick() -> String {
    "quick".into()
}


#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Conditions {
    #[serde(default)]
    pub wetness: f64,
    #[serde(default = "air_c")]
    pub air_c: f64,
    #[serde(default = "road_c")]
    pub road_c: f64,
    #[serde(default, rename = "change")]
    pub changes: Vec<Change>,
}

impl Default for Conditions {
    fn default() -> Self {
        Self { wetness: 0.0, air_c: air_c(), road_c: road_c(), changes: Vec::new() }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Change {
    pub t: f64,
    pub wetness: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(untagged)]
pub enum Lane {
    At(f64),
    Named(LaneName),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum LaneName {
    Line,
    Centre,
    Kerb,
}

impl Default for Lane {
    fn default() -> Self {
        Lane::Named(LaneName::Line)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(untagged)]
pub enum Speed {
    At(f64),
    Line(LineWord),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum LineWord {
    Line,
}

impl Default for Speed {
    fn default() -> Self {
        Speed::At(0.0)
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Start {
    #[serde(default)]
    pub s: Option<f64>,
    #[serde(default)]
    pub straight: Option<usize>,
    #[serde(default)]
    pub corner: Option<usize>,
    #[serde(default)]
    pub kerb: Option<usize>,
    #[serde(default)]
    pub into: f64,
    #[serde(default)]
    pub offset: Lane,
    #[serde(default)]
    pub across: f64,
    #[serde(default)]
    pub yaw_deg: f64,
    #[serde(default)]
    pub speed: Speed,
    #[serde(default = "one")]
    pub speed_share: f64,
    #[serde(default = "yes")]
    pub warm: bool,
    #[serde(default)]
    pub grid: bool,
    #[serde(default)]
    pub pace_g: Option<f64>,
    #[serde(default)]
    pub roll_deg: f64,
    #[serde(default)]
    pub lift: f64,
    #[serde(default)]
    pub jitter: Jitter,
}

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Jitter {
    #[serde(default)]
    pub into: f64,
    #[serde(default)]
    pub across: f64,
    #[serde(default)]
    pub yaw_deg: f64,
    #[serde(default)]
    pub speed: f64,
}

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Key {
    pub t: f64,
    #[serde(default)]
    pub ramp: f64,
    pub throttle: Option<f64>,
    pub brake: Option<f64>,
    pub clutch: Option<f64>,
    pub steer_deg: Option<f64>,
    pub lane: Option<Lane>,
    pub kerb_overlap: Option<f64>,
    pub speed: Option<Speed>,
    pub speed_share: Option<f64>,
    pub robot: Option<bool>,
    pub shift_up_rpm: Option<f64>,
    pub shift_down_rpm: Option<f64>,
    pub reset: Option<bool>,
    pub engine_off: Option<bool>,
    pub starter: Option<bool>,
    pub auto_start: Option<bool>,
    pub noise_steer_deg: Option<f64>,
    pub noise_pedal: Option<f64>,
    pub noise_hz: Option<f64>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Stop {
    pub when: String,
    #[serde(default)]
    pub after: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Measure {
    Max,
    Min,
    Mean,
    First,
    Final,
    Time,
    Distance,
    Count,
    Duration,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(untagged)]
pub enum Bound {
    T(f64),
    When(String),
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Assert {
    pub name: String,
    pub metric: Measure,
    #[serde(default)]
    pub channel: Option<String>,
    #[serde(default)]
    pub event: Option<String>,
    #[serde(default)]
    pub car: Option<u32>,
    #[serde(default)]
    pub from: Option<Bound>,
    #[serde(default)]
    pub to: Option<Bound>,
    #[serde(default)]
    pub when: Option<String>,
    #[serde(default)]
    pub smooth: f64,
    #[serde(default)]
    pub min: Option<f64>,
    #[serde(default)]
    pub max: Option<f64>,
    #[serde(default)]
    pub unit: Option<String>,
    pub source: SourceKind,
    #[serde(default)]
    pub note: Option<String>,
}

#[derive(Debug)]
pub struct Loaded {
    pub spec: Spec,
    pub value: toml::Value,
    pub file: String,
    pub sha256: String,
}

pub const CHANNELS: [(&str, &str, &str); 39] = [
    ("t", "s", "simulated time"),
    ("speed", "m/s", "speed"),
    ("speed_kmh", "km/h", "speed"),
    ("vx", "m/s", "speed along the car's heading"),
    ("long_g", "g", "longitudinal acceleration felt, forward positive"),
    ("lat_g", "g", "lateral acceleration felt, left positive"),
    ("yaw_rate", "deg/s", "yaw rate, left positive"),
    ("slip_deg", "deg", "body slip angle (0 under 1 m/s)"),
    ("abs_slip", "deg", "body slip angle, either side"),
    ("lap_s", "m", "position along the lap"),
    ("offset", "m", "across from the centreline, left positive"),
    ("abs_offset", "m", "across from the centreline, either side"),
    ("progress", "m", "distance covered along the lap since the start"),
    ("laps", "", "laps covered since the start (progress over the lap's length)"),
    ("rescues", "count", "times the marshal put car 0 back"),
    ("distance", "m", "distance driven since the start (path length)"),
    ("rpm", "rpm", "engine speed"),
    ("gear", "", "gear (0 neutral)"),
    ("throttle", "", "throttle applied, 0..1"),
    ("brake", "", "brake applied, 0..1"),
    ("steer_deg", "deg", "steering-wheel angle applied"),
    ("fz_min", "N", "smallest wheel load"),
    ("fz_max", "N", "largest wheel load"),
    ("fz_fl", "N", "front left wheel load"),
    ("fz_fr", "N", "front right wheel load"),
    ("fz_rl", "N", "rear left wheel load"),
    ("fz_rr", "N", "rear right wheel load"),
    ("airborne", "count", "wheels with under 10 N on them"),
    ("on_kerb", "count", "wheels on a kerb"),
    ("off_track", "count", "wheels on grass or gravel"),
    ("stop_force", "N", "largest bump-stop or droop-stop force"),
    ("pitch_deg", "deg", "nose up from level"),
    ("roll_deg", "deg", "left side up from level"),
    ("upright", "", "1 roof up, else 0"),
    ("rollover_force", "N", "the ground's push on the roll hoop, nose and gearbox (a car turned over)"),
    ("wetness", "", "water on the track, 0..1"),
    ("rim_torque", "N m", "steering torque at the rim, left positive"),
    ("slip_max", "", "largest wheel slip ratio, either sign"),
    ("tire_temp", "degC", "hottest tire surface"),
];

const N: usize = CHANNELS.len();

pub fn channel(name: &str) -> Option<usize> {
    CHANNELS.iter().position(|c| c.0 == name)
}

#[derive(Debug, Clone, Default)]
pub struct Telemetry {
    pub rows: Vec<[f64; N]>,
}

impl Telemetry {
    pub fn col(&self, c: usize) -> impl Iterator<Item = f64> + '_ {
        self.rows.iter().map(move |r| r[c])
    }

    pub fn csv(&self, hz: f64) -> String {
        let mut s = String::new();
        let names: Vec<String> = CHANNELS.iter().map(|c| if c.1.is_empty() { c.0.to_string() } else { format!("{} [{}]", c.0, c.1) }).collect();
        let _ = writeln!(s, "{}", names.join(","));
        let mut next = f64::NEG_INFINITY;
        for r in &self.rows {
            if r[0] + 1e-9 < next {
                continue;
            }
            next = r[0] + 1.0 / hz;
            let cells: Vec<String> = r.iter().map(|v| format!("{v:.4}")).collect();
            let _ = writeln!(s, "{}", cells.join(","));
        }
        s
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cond {
    channel: usize,
    op: Op,
    value: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Op {
    Ge,
    Le,
    Gt,
    Lt,
}

impl Cond {
    pub fn parse(text: &str) -> Result<Self, String> {
        for (sym, op) in [(">=", Op::Ge), ("<=", Op::Le), (">", Op::Gt), ("<", Op::Lt)] {
            if let Some((a, b)) = text.split_once(sym) {
                let name = a.trim();
                let channel = channel(name).ok_or_else(|| format!("condition {text:?}: no channel {name:?} (`drive scenario list` lists them)"))?;
                let value: f64 = b.trim().parse().map_err(|_| format!("condition {text:?}: {:?} is not a number", b.trim()))?;
                return Ok(Self { channel, op, value });
            }
        }
        Err(format!("condition {text:?}: expected CHANNEL >= | <= | > | < NUMBER"))
    }

    pub fn holds(&self, row: &[f64; N]) -> bool {
        let v = row[self.channel];
        match self.op {
            Op::Ge => v >= self.value,
            Op::Le => v <= self.value,
            Op::Gt => v > self.value,
            Op::Lt => v < self.value,
        }
    }
}

impl Spec {
    pub fn check(&self) -> Result<(), String> {

        let fin = |what: &str, v: f64| if v.is_finite() { Ok(()) } else { Err(format!("{what} is not a finite number")) };
        if !(self.limit > 0.0 && self.limit.is_finite()) {
            return Err(format!("limit {}: expected a time over 0 s", self.limit));
        }
        if !SUITES.contains(&self.suite.as_str()) {
            return Err(format!("suite {:?}: expected one of {SUITES:?}", self.suite));
        }
        if !(self.checkpoint_s >= DT && self.checkpoint_s.is_finite()) {
            return Err(format!("checkpoint_s {}: expected at least {DT} s", self.checkpoint_s));
        }

        if let Some(hz) = self.sample_hz
            && !(hz > 0.0 && hz <= 1.0 / DT)
        {
            return Err(format!("sample_hz {hz}: expected over 0, at most {}", 1.0 / DT));
        }
        let c = &self.conditions;
        for w in std::iter::once(c.wetness).chain(c.changes.iter().map(|x| x.wetness)) {
            if !(0.0..=1.0).contains(&w) {
                return Err(format!("wetness {w}: expected 0..1"));
            }
        }
        fin("conditions.air_c", c.air_c)?;
        fin("conditions.road_c", c.road_c)?;
        let st = &self.start;
        let places = [st.s.is_some(), st.straight.is_some(), st.corner.is_some(), st.kerb.is_some()].iter().filter(|x| **x).count();
        if places > 1 {
            return Err("start: give one of s, straight, corner, kerb".into());
        }
        for (what, v) in [("start.into", st.into), ("start.across", st.across), ("start.yaw_deg", st.yaw_deg), ("start.speed_share", st.speed_share), ("start.roll_deg", st.roll_deg), ("start.lift", st.lift)] {
            fin(what, v)?;
        }
        if let Speed::At(v) = st.speed
            && !(v >= 0.0 && v.is_finite())
        {
            return Err(format!("start.speed {v}: expected 0 or more"));
        }
        let kerb_lane = |l: &Lane| *l == Lane::Named(LaneName::Kerb);
        if (kerb_lane(&st.offset) || self.inputs.iter().any(|k| k.lane.as_ref().is_some_and(kerb_lane))) && st.kerb.is_none() {
            return Err("lane \"kerb\" needs start.kerb (which kerb)".into());
        }
        let mut last = f64::NEG_INFINITY;
        for (i, k) in self.inputs.iter().enumerate() {
            if !(k.t >= last && k.t.is_finite()) {
                return Err(format!("input {i}: t {} is before the key before it (keys go in time order)", k.t));
            }
            last = k.t;
            if k.ramp < 0.0 {
                return Err(format!("input {i}: ramp {} is negative", k.ramp));
            }
            for (what, v) in [("throttle", k.throttle), ("brake", k.brake)] {
                if let Some(v) = v
                    && !(0.0..=1.0).contains(&v)
                {
                    return Err(format!("input {i}: {what} {v}: expected 0..1"));
                }
            }
            if k.steer_deg.is_some() && k.lane.is_some() {
                return Err(format!("input {i}: steer_deg and lane both set: one steers"));
            }
            if k.speed.is_some() && (k.throttle.is_some() || k.brake.is_some()) {
                return Err(format!("input {i}: speed and throttle/brake both set: one works the pedals"));
            }
            for (what, v) in [("noise_steer_deg", k.noise_steer_deg), ("noise_pedal", k.noise_pedal)] {
                if let Some(v) = v
                    && !(v >= 0.0 && v.is_finite())
                {
                    return Err(format!("input {i}: {what} {v}: expected 0 or more"));
                }
            }
            if let Some(hz) = k.noise_hz
                && !(hz > 0.0 && hz <= 1.0 / DT)
            {
                return Err(format!("input {i}: noise_hz {hz}: expected over 0, at most {}", 1.0 / DT));
            }
        }
        if let Some(s) = &self.stop {
            Cond::parse(&s.when).map_err(|e| format!("stop: {e}"))?;
        }
        let mut names: Vec<&str> = Vec::new();
        for a in &self.asserts {
            let at = |e: String| format!("assert {:?}: {e}", a.name);
            if names.contains(&a.name.as_str()) {
                return Err(at("a second assertion of this name".into()));
            }
            names.push(&a.name);
            match a.metric {
                Measure::Max | Measure::Min | Measure::Mean | Measure::First | Measure::Final => {
                    let c = a.channel.as_deref().ok_or_else(|| at(format!("metric {:?} needs a channel", a.metric)))?;
                    channel(c).ok_or_else(|| at(format!("no channel {c:?}")))?;
                }
                Measure::Count => {
                    a.event.as_deref().ok_or_else(|| at("metric count needs an event (spin, off, barrier, marshal.reset, ...)".into()))?;
                }
                Measure::Duration => {
                    a.when.as_deref().ok_or_else(|| at("metric duration needs when (the condition to time)".into()))?;
                }
                Measure::Time | Measure::Distance => {}
            }
            for b in [&a.from, &a.to].into_iter().flatten() {
                if let Bound::When(c) = b {
                    Cond::parse(c).map_err(at)?;
                }
            }
            if let Some(w) = &a.when {
                Cond::parse(w).map_err(at)?;
            }
            if let (Some(lo), Some(hi)) = (a.min, a.max)
                && lo > hi
            {
                return Err(at(format!("min {lo} over max {hi}")));
            }
        }
        Ok(())
    }

    fn unit(a: &Assert) -> String {
        if let Some(u) = &a.unit {
            return u.clone();
        }
        match a.metric {
            Measure::Time | Measure::Duration => "s".into(),
            Measure::Distance => "m".into(),
            Measure::Count => "count".into(),
            _ => a.channel.as_deref().and_then(channel).map_or(String::new(), |c| CHANNELS[c].1.to_string()),
        }
    }
}

pub fn load(path: &Path, shown: &str) -> Result<Loaded, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{shown}: {e}"))?;
    let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or_default();
    parse(&text, shown, stem)
}

fn parse(text: &str, shown: &str, stem: &str) -> Result<Loaded, String> {
    let value: toml::Value = toml::from_str(text).map_err(|e| format!("{shown}: {e}"))?;
    let spec: Spec = value.clone().try_into().map_err(|e| format!("{shown}: {e}"))?;
    spec.check().map_err(|e| format!("{shown}: {e}"))?;
    if spec.name != stem {
        return Err(format!("{shown}: name {:?} is not the file's name {stem:?}", spec.name));
    }
    if super::list::ALL.iter().any(|s| s.name == spec.name) {
        return Err(format!("{shown}: {:?} is a scenario in code already", spec.name));
    }
    let sha256 = apex_evidence::sha256::of_bytes(text.replace("\r\n", "\n").as_bytes());
    Ok(Loaded { spec, value, file: shown.to_string(), sha256 })
}

fn leaves(prefix: &str, v: &toml::Value, out: &mut Vec<(String, f64)>) {
    match v {
        toml::Value::Float(x) => out.push((prefix.to_string(), *x)),
        toml::Value::Integer(x) => out.push((prefix.to_string(), *x as f64)),
        toml::Value::Table(t) => {
            for (k, x) in t {
                leaves(&if prefix.is_empty() { k.clone() } else { format!("{prefix}.{k}") }, x, out);
            }
        }
        toml::Value::Array(a) => {
            for (i, x) in a.iter().enumerate() {
                leaves(&format!("{prefix}.{i}"), x, out);
            }
        }
        _ => {}
    }
}

pub fn scenario(loaded: Loaded) -> &'static Scenario {
    let loaded: &'static Loaded = Box::leak(Box::new(loaded));
    let mut nums = Vec::new();
    leaves("", &loaded.value, &mut nums);
    let params: Vec<Param> = nums
        .into_iter()
        .map(|(k, v)| Param { key: Box::leak(k.into_boxed_str()), default: v, about: "a number in the spec, by its path" })
        .collect();
    let s = &loaded.spec;
    Box::leak(Box::new(Scenario {
        name: Box::leak(s.name.clone().into_boxed_str()),
        about: Box::leak(s.about.clone().into_boxed_str()),
        seeds: Box::leak((if s.seeds.is_empty() { "the start, by [start.jitter] (none: every seed alike)".to_string() } else { s.seeds.clone() }).into_boxed_str()),
        track: Box::leak(s.track.clone().into_boxed_str()),
        params: Box::leak(params.into_boxed_slice()),
        setup: |_, _, _| Err("a spec is set up by spec::run".into()),
        watch: |_| false,
        checks: &[],
        numbers: numbers_of,
        spec: Some(loaded),
    }))
}

fn numbers_of(r: &Run) -> String {
    r.metrics.iter().map(|m| format!("{} {}", m.name, m.value.map_or("--".into(), |v| format!("{v:.3} {}", m.unit).trim_end().to_string()))).collect::<Vec<_>>().join("; ")
}



pub fn all(data: &Path) -> Result<&'static [&'static Scenario], String> {
    type Cache = Vec<(PathBuf, Result<&'static [&'static Scenario], String>)>;
    static CACHE: Mutex<Cache> = Mutex::new(Vec::new());
    let mut cache = CACHE.lock().unwrap_or_else(|e| e.into_inner());
    if let Some((_, r)) = cache.iter().find(|(d, _)| d == data) {
        return r.clone();
    }
    let r = read_dir(data).map(|v| &*Box::leak(v.into_boxed_slice()));
    cache.push((data.to_path_buf(), r.clone()));
    r
}

fn read_dir(data: &Path) -> Result<Vec<&'static Scenario>, String> {
    let dir = data.join(DIR);
    let mut files: Vec<PathBuf> = match std::fs::read_dir(&dir) {
        Ok(rd) => rd.filter_map(|e| e.ok().map(|e| e.path())).filter(|p| p.extension().is_some_and(|x| x == "toml")).collect(),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Vec::new()),
        Err(e) => return Err(format!("{}: {e}", dir.display())),
    };
    files.sort();
    files
        .iter()
        .map(|p| {
            let shown = format!("data/{DIR}/{}", p.file_name().and_then(|n| n.to_str()).unwrap_or_default());
            load(p, &shown).map(scenario)
        })
        .collect()
}

fn with_set(loaded: &Loaded, params: &Params) -> Result<Spec, String> {
    if params.set.is_empty() {
        return Ok(loaded.spec.clone());
    }
    let mut v = loaded.value.clone();
    for key in &params.set {
        let Some(x) = params.opt(key) else { continue };
        if !set_path(&mut v, key, x) {
            return Err(format!("--set {key}: not a number in the spec"));
        }
    }
    let spec: Spec = v.try_into().map_err(|e| format!("with --set: {e}"))?;
    spec.check().map_err(|e| format!("with --set: {e}"))?;
    Ok(spec)
}

fn set_path(v: &mut toml::Value, path: &str, x: f64) -> bool {
    let mut at = v;
    for part in path.split('.') {
        at = match at {
            toml::Value::Table(t) => match t.get_mut(part) {
                Some(n) => n,
                None => return false,
            },
            toml::Value::Array(a) => match part.parse::<usize>().ok().and_then(|i| a.get_mut(i)) {
                Some(n) => n,
                None => return false,
            },
            _ => return false,
        };
    }
    match at {
        toml::Value::Float(f) => *f = x,
        toml::Value::Integer(i) => *i = x.round() as i64,
        _ => return false,
    }
    true
}

fn value_at(keys: &[Key], t: f64, get: impl Fn(&Key) -> Option<f64>, default: f64) -> f64 {
    let eval = |(t0, from, to, ramp): (f64, f64, f64, f64), t: f64| if ramp > 0.0 && t < t0 + ramp { from + (to - from) * ((t - t0) / ramp).max(0.0) } else { to };
    let mut seg = (0.0, default, default, 0.0);
    for k in keys.iter().take_while(|k| k.t <= t) {
        if let Some(v) = get(k) {
            seg = (k.t, eval(seg, k.t), v, k.ramp);
        }
    }
    eval(seg, t)
}

fn latest<T>(keys: &[Key], t: f64, pick: impl Fn(&Key) -> Option<T>) -> Option<T> {
    keys.iter().take_while(|k| k.t <= t).filter_map(pick).last()
}

struct Timeline {
    keys: Vec<Key>,
    kerb: Option<KerbRun>,
    half_track: f64,
    noted: usize,
    lane_i: f64,
    lane_t: Option<f64>,
    hold: SpeedHold,
    seed: u64,
}

fn noise(seed: u64, k: u64, ch: u64) -> f64 {
    let mut z = seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ k.wrapping_mul(0xBF58_476D_1CE4_E5B9) ^ ch.wrapping_mul(0x94D0_49BB_1331_11EB);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^= z >> 31;
    2.0 * ((z >> 11) as f64 / (1u64 << 53) as f64) - 1.0
}

fn reset(cx: &mut Ctx<'_>) {
    let loc = cx.track.locate(cx.car.state.position, None);
    let st = cx.track.stations()[loc.index];
    let (off, _) = cx.site.line_at(loc.s);
    let p = st.centre + st.left * off;
    let yaw = st.tangent.y.patan2(st.tangent.x) + cx.site.line_yaw(loc.s);
    cx.car.place(p.x, p.y, yaw);
    trace::emit(0, What::Reset { s: loc.s });
}

const LOOK_AHEAD: f64 = 15.0;
const HOLD_THROTTLE_GUESS: f64 = 0.3;
const HOLD_THROTTLE_PER_MS: f64 = 1.0;
const HOLD_LEARN_PER_MS_S: f64 = 1.0;
const HOLD_BRAKE_PER_MS: f64 = 0.2;

#[derive(Clone, Copy, Debug, PartialEq)]
struct SpeedHold {
    level_throttle: f64,
    last_t: Option<f64>,
}

impl Default for SpeedHold {
    fn default() -> Self {
        Self { level_throttle: HOLD_THROTTLE_GUESS, last_t: None }
    }
}

impl SpeedHold {
    fn pedals(&mut self, short: f64, t: f64) -> (f64, f64) {
        let dt = self.last_t.map_or(0.0, |t0| t - t0);
        self.last_t = Some(t);
        let push = HOLD_THROTTLE_PER_MS * short;
        let throttle = self.level_throttle + push;
        let saturated = (throttle >= 1.0 && short > 0.0) || (throttle <= 0.0 && short < 0.0);
        if !saturated {
            self.level_throttle = (self.level_throttle + HOLD_LEARN_PER_MS_S * short * dt).clamp(0.0, 1.0);
        }
        ((self.level_throttle + push).clamp(0.0, 1.0), (-HOLD_BRAKE_PER_MS * short).clamp(0.0, 1.0))
    }
}

const LANE_KI: f64 = 0.02;
const LANE_I_MAX: f64 = 0.1;
const KERB_BLEND: f64 = 30.0;

fn kerb_lane(site: &Site, kerb: &KerbRun, half_track: f64, s: f64, overlap: f64) -> f64 {
    let len = site.track.length();
    let d = (s - kerb.from + 0.5 * len).rem_euclid(len) - 0.5 * len;
    let out = KERB_BLEND.min(0.5 * kerb.length);
    let w = ((d + KERB_BLEND) / KERB_BLEND).clamp(0.0, 1.0) * ((kerb.length - d) / out).clamp(0.0, 1.0);
    let line = site.line_at(s).0;
    if w <= 0.0 {
        return line;
    }
    let st = site.track.stations()[site.track.station_index(s.rem_euclid(len))];
    let onto = if d < 0.0 { 0.0 } else { overlap };
    let on = kerb.side * (st.half_width + onto - half_track);
    line + w * (on - line)
}

impl Timeline {
    fn lane_offset(&self, lane: Lane, ramped: f64, site: &Site, s: f64, overlap: f64) -> f64 {
        match (lane, &self.kerb) {
            (Lane::At(_), _) => ramped,
            (Lane::Named(LaneName::Centre), _) => 0.0,
            (Lane::Named(LaneName::Kerb), Some(k)) => kerb_lane(site, k, self.half_track, s, overlap),
            (Lane::Named(_), _) => site.line_at(s).0,
        }
    }

    fn controls(&mut self, cx: &mut Ctx<'_>) -> Option<Controls> {
        let t = cx.t;
        let keys = &self.keys;
        while self.noted < keys.len() && keys[self.noted].t <= t {
            let k = &keys[self.noted];
            if trace::on() {
                trace::emit(0, What::Input { n: self.noted, keys: describe(k) });
            }
            if k.reset == Some(true) {
                reset(cx);
                (self.lane_i, self.lane_t) = (0.0, None);
                self.hold = SpeedHold::default();
            }
            if k.engine_off == Some(true) {
                cx.car.stop_engine();
            }
            self.noted += 1;
        }
        if let Some(on) = latest(keys, t, |k| k.starter) {
            cx.car.set_starter(on);
        }
        if let Some(on) = latest(keys, t, |k| k.auto_start) {
            cx.car.set_auto_start(on);
        }
        if latest(keys, t, |k| k.robot).unwrap_or(false) {
            return None;
        }
        let up = latest(keys, t, |k| k.shift_up_rpm).unwrap_or(0.0);
        let down = latest(keys, t, |k| k.shift_down_rpm).unwrap_or(0.0);
        let rpm = cx.out.drivetrain.rpm;
        if up > 0.0 && rpm > up {
            cx.car.shift_up();
        } else if down > 0.0 && rpm < down && cx.out.drivetrain.gear > 1 {
            cx.car.shift_down();
        }
        let car = &*cx.car;
        let loc = cx.track.locate(car.state.position, None);
        let vx = car.body_velocity().x;
        let steer_mode = latest(keys, t, |k| k.steer_deg.map(|_| None).or(k.lane.map(Some)));
        let steering_wheel_angle = match steer_mode {
            Some(Some(lane)) => {
                let ramped = value_at(keys, t, |k| if let Some(Lane::At(x)) = k.lane { Some(x) } else { None }, 0.0);
                let overlap = latest(keys, t, |k| k.kerb_overlap).unwrap_or(0.3);
                let s = loc.s + LOOK_AHEAD;
                let st = cx.track.stations()[cx.track.station_index(s.rem_euclid(cx.track.length()))];
                let target = st.centre + st.left * self.lane_offset(lane, ramped, cx.site, s, overlap);
                let to = car.pose().inverse_transform_point(target);
                let p = &car.definition().params;
                let here = self.lane_offset(lane, ramped, cx.site, loc.s, overlap);
                let dt = self.lane_t.map_or(0.0, |t0| t - t0);
                self.lane_i = (self.lane_i + (here - loc.offset) * dt).clamp(-LANE_I_MAX / LANE_KI, LANE_I_MAX / LANE_KI);
                self.lane_t = Some(t);
                let road_wheel = (2.0 * p.geometry.wheelbase * to.y.patan2(to.x).psin() / LOOK_AHEAD).patan() + LANE_KI * self.lane_i;
                p.steering.steering_wheel_for(road_wheel)
            }
            _ => {
                (self.lane_i, self.lane_t) = (0.0, None);
                value_at(keys, t, |k| k.steer_deg, 0.0).to_radians()
            }
        };
        let pedal_mode = latest(keys, t, |k| if k.throttle.is_some() || k.brake.is_some() { Some(None) } else { k.speed.map(Some) });
        let (throttle, brake) = match pedal_mode {
            Some(Some(speed)) => {
                let share = latest(keys, t, |k| k.speed_share).unwrap_or(1.0);
                let want = share
                    * match speed {
                        Speed::At(_) => value_at(keys, t, |k| if let Some(Speed::At(v)) = k.speed { Some(v) } else { None }, 0.0),
                        Speed::Line(_) => cx.site.line_at(loc.s).1,
                    };
                self.hold.pedals(want - vx, t)
            }
            _ => {
                self.hold = SpeedHold::default();
                (value_at(keys, t, |k| k.throttle, 0.0), value_at(keys, t, |k| k.brake, 0.0))
            }
        };
        let clutch = value_at(keys, t, |k| k.clutch, -1.0);
        let mut c = Controls { steering_wheel_angle, throttle, brake, clutch: (clutch >= 0.0).then(|| clutch.min(1.0)) };
        let (ns, np) = (latest(keys, t, |k| k.noise_steer_deg).unwrap_or(0.0), latest(keys, t, |k| k.noise_pedal).unwrap_or(0.0));
        if ns > 0.0 || np > 0.0 {
            let k = (t * latest(keys, t, |k| k.noise_hz).unwrap_or(4.0)).floor() as u64;
            c.steering_wheel_angle += ns.to_radians() * noise(self.seed, k, 1);
            c.throttle = (c.throttle + np * noise(self.seed, k, 2)).clamp(0.0, 1.0);
            c.brake = (c.brake + np * noise(self.seed, k, 3)).clamp(0.0, 1.0);
        }
        Some(c)
    }
}

fn describe(k: &Key) -> String {
    let mut parts = Vec::new();
    let mut num = |name: &str, v: Option<f64>| {
        if let Some(v) = v {
            parts.push(format!("{name}={v}"));
        }
    };
    num("throttle", k.throttle);
    num("brake", k.brake);
    num("clutch", k.clutch);
    num("steer_deg", k.steer_deg);
    num("speed_share", k.speed_share);
    num("kerb_overlap", k.kerb_overlap);
    num("shift_up_rpm", k.shift_up_rpm);
    num("shift_down_rpm", k.shift_down_rpm);
    num("noise_steer_deg", k.noise_steer_deg);
    num("noise_pedal", k.noise_pedal);
    num("noise_hz", k.noise_hz);
    if let Some(l) = k.lane {
        parts.push(format!("lane={}", lane_word(l)));
    }
    if let Some(s) = k.speed {
        parts.push(match s {
            Speed::At(v) => format!("speed={v}"),
            Speed::Line(_) => "speed=line".into(),
        });
    }
    if let Some(r) = k.robot {
        parts.push(format!("robot={r}"));
    }
    for (name, v) in [("reset", k.reset), ("engine_off", k.engine_off), ("starter", k.starter), ("auto_start", k.auto_start)] {
        if let Some(v) = v {
            parts.push(format!("{name}={v}"));
        }
    }

    if k.ramp > 0.0 {
        parts.push(format!("over {} s", k.ramp));
    }
    parts.join(" ")
}

fn lane_word(l: Lane) -> String {
    match l {
        Lane::At(x) => format!("{x}"),
        Lane::Named(LaneName::Line) => "line".into(),
        Lane::Named(LaneName::Centre) => "centre".into(),
        Lane::Named(LaneName::Kerb) => "kerb".into(),
    }
}

fn set_up(site: &Arc<Site>, spec: &Spec, params: &Params, seed: u64) -> Result<(Setup, String), String> {
    let mut s = Setup::new(site, spec.start.warm, params);
    if let Some(g) = spec.start.pace_g {
        s.pace(g);
    }
    let st = &spec.start;
    let track = &site.track;
    let kerbs = site.kerbs();
    let base = if let Some(x) = st.s {
        x
    } else if let Some(i) = st.straight {
        let v = site.straights();
        v.get(i).ok_or(format!("start.straight {i}: the track has {} straights", v.len()))?.0
    } else if let Some(i) = st.corner {
        let v = site.corners();
        v.get(i).ok_or(format!("start.corner {i}: the track has {} bends", v.len()))?.0
    } else if let Some(i) = st.kerb {
        kerbs.get(i).ok_or(format!("start.kerb {i}: the track has {} kerbs", kerbs.len()))?.from
    } else {
        0.0
    };
    let kerb = st.kerb.and_then(|i| kerbs.get(i)).copied();
    let at = (base + st.into + st.jitter.into * jitter(seed, 1)).rem_euclid(track.length());
    let half_track = 0.5 * site.def.params.geometry.track_front;
    let lane = match st.offset {
        Lane::At(x) => x,
        Lane::Named(LaneName::Centre) => 0.0,
        Lane::Named(LaneName::Line) => site.line_at(at).0,
        Lane::Named(LaneName::Kerb) => kerb.map_or(0.0, |k| kerb_lane(site, &k, half_track, at, 0.3)),
    };
    let offset = lane + st.across + st.jitter.across * jitter(seed, 2);
    let yaw = if st.offset == Lane::Named(LaneName::Line) { site.line_yaw(at) } else { 0.0 } + (st.yaw_deg + st.jitter.yaw_deg * jitter(seed, 3)).to_radians();
    let speed = st.speed_share
        * match st.speed {
            Speed::At(v) => v,
            Speed::Line(_) => site.line_at(at).1,
        }
        + st.jitter.speed * jitter(seed, 4);
    if !st.grid {
        s.place(at, offset, yaw, speed.max(0.0));
        if st.roll_deg != 0.0 || st.lift != 0.0 {
            s.turn_over(st.roll_deg.to_radians(), st.lift);
        }
    }
    let place = match (st.straight, st.corner, st.kerb) {
        _ if st.grid => "grid slot 1".into(),
        (Some(i), _, _) => format!("straight {i} (by length) + {:.1} m", st.into),
        (_, Some(i), _) => format!("bend {i} + {:.1} m", st.into),
        (_, _, Some(i)) => format!("{} + {:.1} m", kerb_line(i, &kerbs[i]), st.into),
        _ => "s".into(),
    };
    let over = if st.roll_deg == 0.0 { String::new() } else { format!(", rolled {:.0} deg and lifted {:.2} m", st.roll_deg, st.lift) };
    let where_ = format!("start: {place}: s={at:.1} m, {offset:.2} m across, turned {:.1} deg, {:.2} m/s{over}; wetness {}, air {} degC", yaw.to_degrees(), speed.max(0.0), spec.conditions.wetness, spec.conditions.air_c);
    let air = apex_tire::Ambient::from_celsius(spec.conditions.air_c, spec.conditions.road_c);
    let surface = site.track_at(spec.conditions.wetness).map_err(|e| e.to_string())?;
    let car = &mut s.focus;
    car.set_ambient(air);
    car.set_surface(Arc::clone(&surface));
    if !st.warm {
        car.set_tire_temperatures(air.air);
        car.set_brake_temperatures(air.air);
    }
    let mut timeline = Timeline { keys: spec.inputs.clone(), kerb, half_track, noted: 0, lane_i: 0.0, lane_t: None, hold: SpeedHold::default(), seed };
    s.marshal_scripted(spec.marshal);
    s.script(move |cx| timeline.controls(cx));
    Ok((s, where_))
}

fn sample(w: &World, distance: f64, wetness: f64, track: &Track) -> [f64; N] {
    let car = &w.focus;
    let (out, ctl) = w.focus_step();
    let v = car.state.velocity;
    let speed = v.length();
    let bv = car.body_velocity();
    let at = w.at();
    let fz = out.corners.map(|c| c.fz);
    let materials = out.corners.map(|c| track.material_at(c.contact));
    let fwd = car.state.orientation.rotate(apex_core::math::Vec3::X);
    let left = car.state.orientation.rotate(apex_core::math::Vec3::Y);
    let level = |d: apex_core::math::Vec3| d.z.patan2(d.x.phypot(d.y)).to_degrees();
    let slip = if speed > 1.0 { bv.y.patan2(bv.x).to_degrees() } else { 0.0 };
    [
        w.t,
        speed,
        speed * 3.6,
        bv.x,
        out.acceleration.x / GRAVITY,
        out.acceleration.y / GRAVITY,
        car.state.angular_velocity.z.to_degrees(),
        slip,
        slip.abs(),
        at.s,
        at.offset,
        at.offset.abs(),
        w.progress(),
        w.progress() / track.length(),
        f64::from(w.rescues()),
        distance,
        out.drivetrain.rpm,
        f64::from(out.drivetrain.gear),
        ctl.throttle,
        ctl.brake,
        ctl.steering_wheel_angle.to_degrees(),
        fz.iter().copied().fold(f64::INFINITY, f64::min),
        fz.iter().copied().fold(f64::NEG_INFINITY, f64::max),
        fz[0],
        fz[1],
        fz[2],
        fz[3],
        fz.iter().filter(|f| **f < 10.0).count() as f64,
        materials.iter().filter(|m| **m == Material::Kerb).count() as f64,
        materials.iter().filter(|m| matches!(m, Material::Grass | Material::Gravel)).count() as f64,
        out.corners.iter().map(|c| c.stop_force.abs()).fold(0.0, f64::max),
        level(fwd),
        level(left),
        if w.upright() { 1.0 } else { 0.0 },
        out.rollover_force,
        wetness,
        out.steering_torque,
        out.corners.iter().map(|c| c.wheel.slip_ratio.abs()).fold(0.0, f64::max),
        car.tire_temperatures().iter().map(|t| t.surface).fold(f64::NEG_INFINITY, f64::max) - 273.15,
    ]
}

struct Sim {
    events: Vec<trace::Event>,
    telemetry: Telemetry,
    t: f64,
    end: super::CarEnd,
    roster: Vec<String>,
    breach: Option<super::world::Breach>,
    checkpoints: Vec<(f64, u64)>,
    failed: Option<String>,
}

fn world_digest(w: &World) -> u64 {
    apex_core::digest::debug_digest(&w.focus.state_digest())
}

pub fn run(scenario: &'static Scenario, loaded: &'static Loaded, seed: u64, params: Params, data: &Path) -> Run {
    let wall = Instant::now();
    let mut run = Run::new(scenario, seed, params);
    let spec = match with_set(loaded, &run.params) {
        Ok(s) => s,
        Err(e) => {
            run.error = Some(e);
            return run;
        }
    };
    let site = match Site::get(data, &spec.track, run.params.car_or(&spec.car)) {
        Ok(s) => s,
        Err(e) => {
            run.error = Some(format!("set-up: {e}"));
            return run;
        }
    };
    let a = match simulate(&site, &spec, &run.params, seed) {
        Ok(s) => s,
        Err(e) => {
            run.error = Some(format!("set-up: {e}"));
            return run;
        }
    };
    let b = if spec.repeat {
        let mut p = run.params.clone();
        p.inject = None;
        match simulate(&site, &spec, &p, seed) {
            Ok(s) => Some(s),
            Err(e) => {
                run.error = Some(format!("repeat: {e}"));
                return run;
            }
        }
    } else {
        None
    };
    run.events = a.events.clone();
    run.t = a.t;
    run.end = Some(a.end.clone());
    run.roster = a.roster.clone();
    run.error = a.failed.clone();
    for x in &spec.asserts {
        let (metric, verdict) = judge(x, &a.telemetry, &run, &loaded.file);
        run.verdicts.push((Box::leak(x.name.clone().into_boxed_str()), verdict.0, verdict.1));
        run.metrics.push(metric);
    }
    run.breach = a.breach.clone();
    run.verdicts.push(super::invariants_verdict(&run));
    if let Some(br) = &a.breach {
        run.min_trace = Some(breach_trace(&run, &a, br));
    }
    if let Some(b) = &b {
        let (verdict, min) = reproduced(&run, &a, b);
        run.verdicts.push(verdict);
        if let Some(m) = min {
            run.min_trace = Some(m);
        }
    }
    run.telemetry = Some(a.telemetry);
    run.wall = wall.elapsed().as_secs_f64();
    run
}

fn simulate(site: &Arc<Site>, spec: &Spec, params: &Params, seed: u64) -> Result<Sim, String> {
    let (setup, where_) = set_up(site, spec, params, seed)?;
    trace::start();
    let mut w = setup.start();
    let mut roster = super::roster(&w);
    roster.push(where_);
    let check_every = ((spec.checkpoint_s / DT).round() as u64).max(1);
    let mut checkpoints = vec![(0.0, world_digest(&w))];
    let steps = (spec.limit / DT).round() as u64;
    let every = spec.sample_hz.map_or(1, |hz| ((1.0 / (hz * DT)).round() as u64).max(1));
    let stop = spec.stop.as_ref().and_then(|s| Cond::parse(&s.when).ok().map(|c| (c, s.after)));
    let mut changes: Vec<&Change> = spec.conditions.changes.iter().collect();
    changes.sort_by(|a, b| a.t.total_cmp(&b.t));
    let mut next_change = 0;
    let mut wetness = spec.conditions.wetness;
    let mut distance = 0.0;
    let mut telemetry = Telemetry::default();
    let mut stopped_at: Option<f64> = None;
    let mut failed: Option<String> = None;
    telemetry.rows.push(sample(&w, 0.0, wetness, &site.track));
    while w.steps < steps {
        while next_change < changes.len() && changes[next_change].t <= w.t {
            let c = changes[next_change];
            next_change += 1;
            match site.track_at(c.wetness) {
                Ok(track) => {
                    w.focus.set_surface(Arc::clone(&track));
                    wetness = c.wetness;
                    trace::emit(super::world::NO_CAR, What::Wetness(wetness));
                }
                Err(e) => failed = Some(format!("wetness {}: {e}", c.wetness)),
            }
        }
        if failed.is_some() {
            break;
        }
        w.step();
        if w.breach.is_some() {
            break;
        }
        if w.steps % check_every == 0 {
            checkpoints.push((w.t, world_digest(&w)));
        }
        distance += w.focus.state.velocity.length() * DT;
        let row = sample(&w, distance, wetness, &site.track);
        if w.steps % every == 0 {
            telemetry.rows.push(row);
        }
        if let Some((cond, after)) = stop {
            if stopped_at.is_none() && cond.holds(&row) {
                stopped_at = Some(w.t);
                if w.steps % every != 0 {
                    telemetry.rows.push(row);
                }
            }
            if stopped_at.is_some_and(|t| w.t >= t + after) {
                break;
            }
        }
    }
    if w.breach.is_none() && checkpoints.last().is_some_and(|c| c.0 < w.t) {
        checkpoints.push((w.t, world_digest(&w)));
    }
    Ok(Sim { events: trace::finish(), telemetry, t: w.t, end: super::car_end(&w), roster, breach: w.breach.clone(), checkpoints, failed })
}

const BEFORE_BREACH: f64 = 3.0;

fn min_header(run: &Run, why: &str) -> String {
    let mut s = format!("# minimal trace: scenario {} seed {} on {}\n# {why}\n", run.scenario.name, run.seed, run.scenario.track);
    if let Some(l) = run.scenario.spec {
        s += &format!("# spec {} sha256 {}\n", l.file, l.sha256);
    }
    if let Some(i) = run.params.inject {
        s += &format!("# fault injected: {i} (--inject)\n");
    }
    if !run.params.set.is_empty() {
        s += &format!("# set: {}\n", run.params.changed());
    }
    s
}

fn breach_trace(run: &Run, a: &Sim, br: &super::world::Breach) -> String {
    let from = br.t - BEFORE_BREACH;
    let mut s = min_header(run, &format!("{br}; the {BEFORE_BREACH} s before it"));
    s += &format!("# state: {}\n#     time car  event           details\n", br.state);
    for e in a.events.iter().filter(|e| e.t >= from - 1e-9) {
        s += &format!("{e}\n");
    }
    s += "# car 0, last samples:\n";
    s += &rows_text(a.telemetry.rows.iter().filter(|r| r[0] >= br.t - 0.5).collect::<Vec<_>>().as_slice());
    s
}

fn rows_text(rows: &[&[f64; N]]) -> String {
    let names: Vec<&str> = CHANNELS.iter().map(|c| c.0).collect();
    let mut s = format!("# {}\n", names.join(" "));
    for r in rows.iter().rev().take(25).rev() {
        s += &format!("# {}\n", r.iter().map(|v| format!("{v:.4}")).collect::<Vec<_>>().join(" "));
    }
    s
}

fn reproduced(run: &Run, a: &Sim, b: &Sim) -> ((&'static str, bool, String), Option<String>) {
    const NAME: &str = "reproducible";
    let n = a.checkpoints.len().min(b.checkpoints.len());
    let first = (0..n).find(|&i| a.checkpoints[i] != b.checkpoints[i]).or((a.checkpoints.len() != b.checkpoints.len()).then_some(n));
    let Some(i) = first else {
        return ((NAME, true, format!("{} checkpoints identical, every {} s to {:.1} s", n, if n > 1 { a.checkpoints[1].0 - a.checkpoints[0].0 } else { 0.0 }, a.t)), None);
    };
    let same = if i > 0 { a.checkpoints[i - 1].0 } else { 0.0 };
    let at = a.checkpoints.get(i).or(b.checkpoints.get(i)).map_or(a.t.min(b.t), |c| c.0);
    let di = a.telemetry.rows.iter().zip(&b.telemetry.rows).position(|(x, y)| x.iter().zip(y.iter()).any(|(p, q)| p.to_bits() != q.to_bits()));
    let diff = di.map(|i| (&a.telemetry.rows[i], &b.telemetry.rows[i]));
    let channels = diff.map_or(String::new(), |(x, y)| {
        CHANNELS.iter().enumerate().filter(|(c, _)| x[*c].to_bits() != y[*c].to_bits()).map(|(c, ch)| format!("{} {} vs {}", ch.0, x[c], y[c])).take(6).collect::<Vec<_>>().join(", ")
    });
    let first_sample = diff.map_or(at, |(x, _)| x[0]);
    let why = format!("the two runs' states first differ by the checkpoint at {at:.3} s (identical at {same:.3} s); car 0's telemetry first differs at {first_sample:.3} s: {}", if channels.is_empty() { "no channel (another car, or state not sampled)".into() } else { channels.clone() });
    let mut s = min_header(run, &why);
    s += "#     time car  event           details (run A, then run B: the events from the last identical checkpoint)\n";
    let window = |sim: &Sim, tag: &str| sim.events.iter().filter(|e| e.t >= same - 1e-9 && e.t <= at + 1e-9).map(|e| format!("{tag} {e}\n")).collect::<String>();
    s += &window(a, "A");
    s += &window(b, "B");
    if let Some(i) = di {
        s += "# car 0 at the samples around the first that differs, run A then run B:\n";
        for sim in [a, b] {
            s += &rows_text(&sim.telemetry.rows.iter().skip(i.saturating_sub(2)).take(5).collect::<Vec<_>>());
        }
    }
    let detail = format!("not reproduced: {why}");
    ((NAME, false, detail), Some(s))
}

fn smoothed(v: &[f64], n: usize) -> Vec<f64> {
    if n <= 1 {
        return v.to_vec();
    }
    let mut out = Vec::with_capacity(v.len());
    let mut sum = 0.0;
    for i in 0..v.len() {
        sum += v[i];
        if i >= n {
            sum -= v[i - n];
        }
        out.push(sum / (i + 1).min(n) as f64);
    }
    out
}

fn judge(a: &Assert, tel: &Telemetry, run: &Run, file: &str) -> (Metric, (bool, String)) {
    let unit = Spec::unit(a);
    let (value, why) = measure(a, tel, run);
    let source = {
        let s = Source::new(a.source, format!("{file}#{}", a.name));
        match &a.note {
            Some(n) => s.note(n.clone()),
            None => s,
        }
    };
    let band = match (a.min, a.max) {
        (Some(lo), Some(hi)) => format!("{lo}..{hi}"),
        (Some(lo), None) => format!(">= {lo}"),
        (None, Some(hi)) => format!("<= {hi}"),
        (None, None) => "not judged".into(),
    };
    let kind = serde_json::to_value(a.source).ok().and_then(|v| v.as_str().map(String::from)).unwrap_or_default();
    let shown = |v: f64| format!("{v:.3} {unit}").trim_end().to_string();
    match (a.min, a.max) {
        (None, None) => {
            let m = Metric::info(a.name.clone(), value, &unit);
            let found = value.map_or(format!("not measured: {why}"), |v| format!("{} (reported)", shown(v)));
            (m, (true, found))
        }
        (lo, hi) => {
            let th = Threshold { min: lo, max: hi, source };
            let m = Metric::judged(a.name.clone(), value, &unit, th);
            let pass = m.status == Some(apex_evidence::Status::Pass);
            let found = match value {
                Some(v) => format!("{} ({band} {unit}, {kind})", shown(v)).replace("  ", " "),
                None => format!("not measured: {why} ({band} {unit}, {kind})"),
            };
            (m, (pass, found))
        }
    }
}

fn measure(a: &Assert, tel: &Telemetry, run: &Run) -> (Option<f64>, String) {
    let rows = &tel.rows;
    if rows.is_empty() {
        return (None, "no telemetry".into());
    }
    let first_where = |from: usize, c: &str| -> Option<usize> {
        let cond = Cond::parse(c).ok()?;
        (from..rows.len()).find(|&i| cond.holds(&rows[i]))
    };
    let i0 = match &a.from {
        None => 0,
        Some(Bound::T(t)) => match rows.iter().position(|r| r[0] >= *t - 1e-9) {
            Some(i) => i,
            None => return (None, format!("the run ended before {t} s")),
        },
        Some(Bound::When(c)) => match first_where(0, c) {
            Some(i) => i,
            None => return (None, format!("never {c}")),
        },
    };
    let i1 = match &a.to {
        None => rows.len() - 1,
        Some(Bound::T(t)) => match rows.iter().rposition(|r| r[0] <= *t + 1e-9) {
            Some(i) if i >= i0 => i,
            _ => return (None, format!("the window ends ({t} s) before it starts")),
        },
        Some(Bound::When(c)) => match first_where(i0, c) {
            Some(i) => i,
            None => return (None, format!("never {c} (by {:.2} s)", rows[rows.len() - 1][0])),
        },
    };
    let (t0, t1) = (rows[i0][0], rows[i1][0]);
    match a.metric {
        Measure::Time => (Some(t1 - t0), String::new()),
        Measure::Distance => {
            let d = channel("distance").unwrap_or(0);
            (Some(rows[i1][d] - rows[i0][d]), String::new())
        }
        Measure::Duration => {
            let Some(cond) = a.when.as_deref().and_then(|w| Cond::parse(w).ok()) else { return (None, "no condition".into()) };
            let held = (i0..i1).filter(|&i| cond.holds(&rows[i])).map(|i| rows[i + 1][0] - rows[i][0]).fold(0.0, |a, b| a + b);
            (Some(held), String::new())
        }
        Measure::Count => {
            let name = a.event.as_deref().unwrap_or_default();
            let end = if a.to.is_none() { f64::INFINITY } else { t1 };
            let car = |e: &trace::Event| a.car.is_none_or(|c| e.car == c);
            (Some(run.events.iter().filter(|e| e.name() == name && car(e) && e.t >= t0 - 1e-9 && e.t <= end + 1e-9).count() as f64), String::new())
        }
        m => {
            let Some(c) = a.channel.as_deref().and_then(channel) else { return (None, "no channel".into()) };
            let dt = if rows.len() > 1 { (rows[rows.len() - 1][0] - rows[0][0]) / (rows.len() - 1) as f64 } else { DT };
            let n = (a.smooth / dt.max(1e-9)).round() as usize;
            let series = smoothed(&tel.col(c).collect::<Vec<_>>(), n);
            let when = a.when.as_deref().and_then(|w| Cond::parse(w).ok());
            let picked: Vec<f64> = (i0..=i1).filter(|&i| when.is_none_or(|w| w.holds(&rows[i]))).map(|i| series[i]).collect();
            if picked.is_empty() {
                return (None, format!("no samples in the window{}", a.when.as_deref().map_or(String::new(), |w| format!(" where {w}"))));
            }
            let v = match m {
                Measure::Max => picked.iter().copied().fold(f64::NEG_INFINITY, f64::max),
                Measure::Min => picked.iter().copied().fold(f64::INFINITY, f64::min),
                Measure::Mean => picked.iter().sum::<f64>() / picked.len() as f64,
                Measure::First => picked[0],
                _ => picked[picked.len() - 1],
            };
            (Some(v), String::new())
        }
    }
}

pub fn list_lines(sc: &Scenario, loaded: &Loaded) -> String {
    let mut s = String::new();
    let spec = &loaded.spec;
    let _ = writeln!(s, "{} ({}, {}): {}", sc.name, spec.track, loaded.file, sc.about);
    let _ = writeln!(s, "    seeds: {}", sc.seeds);
    for a in &spec.asserts {
        let band = match (a.min, a.max) {
            (Some(lo), Some(hi)) => format!("{lo}..{hi}"),
            (Some(lo), None) => format!(">= {lo}"),
            (None, Some(hi)) => format!("<= {hi}"),
            (None, None) => "reported".into(),
        };
        let kind = serde_json::to_value(a.source).ok().and_then(|v| v.as_str().map(String::from)).unwrap_or_default();
        let _ = writeln!(s, "    check: {} ({band} {}, {kind})", a.name, Spec::unit(a));
    }
    let _ = writeln!(s, "    --set: any number in the file by its path (limit, start.speed, input.0.throttle, assert.0.max, ...)");
    s
}

fn kerb_line(k: usize, r: &KerbRun) -> String {
    format!("kerb {k} of the lap's: from {:.0} m, {:.0} m long, on the {}", r.from, r.length, if r.side > 0.0 { "left" } else { "right" })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn key(t: f64) -> Key {
        Key { t, ..Key::default() }
    }

    #[test]
    fn values_hold_and_ramp() {
        let keys = vec![Key { throttle: Some(1.0), ..key(0.0) }, Key { throttle: Some(0.0), ramp: 2.0, ..key(4.0) }, Key { brake: Some(1.0), ..key(5.0) }];
        let th = |t| value_at(&keys, t, |k| k.throttle, 0.0);
        assert_eq!(th(0.0), 1.0);
        assert_eq!(th(3.9), 1.0);
        assert!((th(5.0) - 0.5).abs() < 1e-12);
        assert_eq!(th(6.5), 0.0);
        assert_eq!(value_at(&keys, 4.9, |k| k.brake, 0.0), 0.0);
        assert_eq!(value_at(&keys, 5.0, |k| k.brake, 0.0), 1.0);
    }

    fn held_after(level: f64, authority: f64, seconds: f64) -> (f64, f64) {
        let mut hold = SpeedHold::default();
        let (want, dt) = (27.7778, 0.002);
        let mut v = want;
        let mut throttle = 0.0;
        for i in 0..(seconds / dt) as usize {
            let (th, brake) = hold.pedals(want - v, i as f64 * dt);
            throttle = th;
            v += authority * (th - level - brake) * dt;
        }
        (want - v, throttle)
    }

    #[test]
    fn the_speed_hold_learns_the_throttle_that_holds_the_speed() {
        for level in [0.1, 0.3, 0.38, 0.7] {
            for authority in [2.0, 6.0] {
                let (short, throttle) = held_after(level, authority, 10.0);
                assert!(short.abs() < 1e-3, "{level} {authority}: {short} m/s short");
                assert!((throttle - level).abs() < 1e-3, "{level} {authority}: throttle {throttle}");
            }
        }
    }

    #[test]
    fn the_speed_hold_does_not_wind_up_while_the_throttle_is_flat_out() {
        let mut hold = SpeedHold::default();
        for i in 0..1000 {
            hold.pedals(20.0, i as f64 * 0.01);
        }
        assert_eq!(hold.level_throttle, HOLD_THROTTLE_GUESS);
        let (throttle, brake) = hold.pedals(-0.5, 10.0);
        assert!(throttle == 0.0 && brake > 0.0, "{throttle} {brake}");
    }

    #[test]
    fn conditions_parse() {
        let c = Cond::parse("speed_kmh >= 100").unwrap();
        let mut row = [0.0; N];
        row[2] = 99.9;
        assert!(!c.holds(&row));
        row[2] = 100.0;
        assert!(c.holds(&row));
        assert!(Cond::parse("nothing > 1").is_err());
        assert!(Cond::parse("speed = 1").is_err());
    }

    #[test]
    fn set_reaches_any_number() {
        let mut v: toml::Value = toml::from_str("limit = 10\n[start]\nspeed = 1.5\n[[input]]\nt = 0.0\nbrake = 1.0\n").unwrap();
        assert!(set_path(&mut v, "start.speed", 3.0));
        assert!(set_path(&mut v, "input.0.brake", 0.5));
        assert!(set_path(&mut v, "limit", 12.4));
        assert!(!set_path(&mut v, "input.1.brake", 0.5));
        assert!(!set_path(&mut v, "start.nothing", 0.5));
        assert_eq!(v["start"]["speed"].as_float(), Some(3.0));
        assert_eq!(v["input"][0]["brake"].as_float(), Some(0.5));
        assert_eq!(v["limit"].as_integer(), Some(12));
    }

    fn data() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    fn run_spec(name: &str, seed: u64, set: &[(String, f64)]) -> Run {
        let sc = super::super::find_in(&data(), name).expect("a spec");
        super::super::run(sc, seed, Params::of(sc, set), &data())
    }

    fn failures_of(specs: Vec<&'static Scenario>) -> Vec<String> {
        let runs: Vec<_> = specs
            .into_iter()
            .map(|sc| std::thread::Builder::new().stack_size(16 << 20).spawn(move || super::super::run(sc, 1, Params::of(sc, &[]), &data())).expect("a thread"))
            .collect();
        let mut bad = Vec::new();
        for h in runs {
            let r = h.join().expect("the run finished");
            println!("{}: {:.0} s simulated in {:.1} s: {}", r.scenario.name, r.t, r.wall, (r.scenario.numbers)(&r));
            if let Some(e) = &r.error {
                bad.push(format!("{}: {e}", r.scenario.name));
            }
            for (check, ok, what) in &r.verdicts {
                if !ok {
                    bad.push(format!("{}: {check}: {what}", r.scenario.name));
                }
            }
        }
        bad
    }

    #[test]
    #[ignore = "minutes: cargo test -p apex-drive long_suite -- --ignored"]
    fn long_suite_passes() {
        let long = super::super::long_in(&data()).expect("the specs load");
        assert!(long.len() >= 4, "{} long specs", long.len());
        assert!(long.iter().all(|s| s.spec.is_some_and(|l| l.spec.repeat)), "every long spec is run twice");
        let bad = failures_of(long);
        assert!(bad.is_empty(), "{}", bad.join("\n"));
    }

    #[test]
    fn a_repeat_finds_a_run_that_does_not_reproduce() {
        let text = std::fs::read_to_string(data().join("scenarios/ff1600_braking.toml")).unwrap().replace("name = \"ff1600_braking\"", "name = \"x_repeat\"").replace("limit = 10.0", "limit = 10.0\nrepeat = true\ncheckpoint_s = 0.5");
        let sc = scenario(parse(&text, "x_repeat.toml", "x_repeat").unwrap());
        let r = super::super::run(sc, 1, Params::of(sc, &[]), &data());
        assert!(r.verdicts.iter().any(|v| v.0 == "reproducible" && v.1), "{:?}", r.verdicts);
        let mut p = Params::of(sc, &[]);
        p.inject = Some(apex_vehicle::invariants::Inject::parse("nudge@700").unwrap());
        let r = super::super::run(sc, 1, p, &data());
        let v = r.verdicts.iter().find(|v| v.0 == "reproducible").expect("the check");
        assert!(!v.1 && v.2.contains("first differs at 0.701 s"), "{}", v.2);
        assert!(r.verdicts.iter().any(|v| v.0 == super::super::INVARIANTS_CHECK && v.1), "a nudge breaks no invariant");
        let m = r.min_trace.expect("a minimal trace");
        assert!(m.contains("fault injected: nudge@700") && m.contains("identical at 0.500 s"), "{m}");
    }

    #[test]
    fn a_broken_invariant_leaves_a_minimal_trace() {
        let sc = super::super::find_in(&data(), "ff1600_launch").unwrap();
        let mut p = Params::of(sc, &[]);
        p.inject = Some(apex_vehicle::invariants::Inject::parse("nan@4000").unwrap());
        let r = super::super::run(sc, 1, p, &data());
        let m = r.min_trace.expect("a minimal trace");
        assert!(m.contains("c0 state.finite at 4.000 s (step 4000)") && m.contains("# state: pos ("), "{m}");
        assert!(!m.contains("input 0:"), "{m}");
    }

    #[test]
    fn an_unmeasured_assertion_fails() {
        let text = std::fs::read_to_string(data().join("scenarios/ff1600_launch.toml")).unwrap().replace("name = \"ff1600_launch\"", "name = \"x_missed\"").replace("to = \"speed_kmh >= 100\"", "to = \"speed_kmh >= 400\"");
        let sc = scenario(parse(&text, "x_missed.toml", "x_missed").unwrap());
        let r = super::super::run(sc, 1, Params::of(sc, &[]), &data());
        let v = r.verdicts.iter().find(|v| v.0 == "0-100 km/h").expect("the check");
        assert!(!v.1 && v.2.contains("not measured: never speed_kmh >= 400"), "{}", v.2);
        assert_eq!(r.metrics[0].status, Some(apex_evidence::Status::Fail));
    }

    #[test]
    fn every_spec_passes() {
        let specs = all(&data()).expect("the specs load");
        for name in ["ff1600_launch", "ff1600_braking", "ff1600_skidpad", "ff1600_kerb"] {
            assert!(specs.iter().any(|s| s.name == name), "{name} is missing");
        }
        let quick: Vec<&'static Scenario> = specs.iter().copied().filter(|s| s.spec.is_some_and(|l| l.spec.suite == "quick")).collect();
        let bad = failures_of(quick);
        assert!(bad.is_empty(), "{}", bad.join("\n"));
    }

    #[test]
    fn a_spec_repeats_exactly() {
        let a = run_spec("ff1600_braking", 1, &[]);
        let b = run_spec("ff1600_braking", 1, &[]);
        let bits = |r: &Run| r.telemetry.as_ref().map(|t| t.rows.iter().flat_map(|row| row.iter().map(|v| v.to_bits())).collect::<Vec<_>>());
        assert!(a.telemetry.as_ref().is_some_and(|t| t.rows.len() > 100));
        assert_eq!(bits(&a), bits(&b));
        assert_eq!(super::super::runner::trace_text(&a), super::super::runner::trace_text(&b));
    }

    #[test]
    fn the_braking_stop_does_not_depend_on_where_it_starts() {
        let stop = |into: f64| {
            let r = run_spec("ff1600_braking", 1, &[("start.into".into(), into)]);
            r.metrics.iter().find(|m| m.name.contains("stopping")).and_then(|m| m.value).expect("a distance")
        };
        let stops: Vec<f64> = [100.0, 150.0, 250.0].into_iter().map(stop).collect();
        let spread = stops.iter().copied().fold(f64::NEG_INFINITY, f64::max) - stops.iter().copied().fold(f64::INFINITY, f64::min);
        assert!(spread < 0.3, "stops {stops:?} m");
    }

    #[test]
    fn set_changes_a_spec() {
        let r = run_spec("ff1600_braking", 1, &[("start.speed".into(), 20.0), ("input.0.speed".into(), 20.0)]);
        assert_eq!(r.params.set, vec!["start.speed".to_string(), "input.0.speed".to_string()]);
        let d = r.metrics.iter().find(|m| m.name.contains("stopping")).and_then(|m| m.value).expect("a distance");
        assert!(d > 12.0 && d < 22.0, "{d} m");
        assert!(r.verdicts.iter().any(|v| !v.1), "its band is for 100 km/h: it fails");
        let sc = super::super::find_in(&data(), "ff1600_braking").unwrap();
        assert!(super::super::runner::check_set(&[sc], &[("start.nothing".into(), 1.0)]).is_err());
    }

    #[test]
    fn bad_specs_are_refused() {
        let base = "name = \"x\"
about = \"\"
track = \"zandvoort\"
limit = 5.0
[start]
s = 0.0
";
        assert!(parse(base, "x.toml", "x").is_ok());
        let err = |extra: &str| parse(&format!("{base}{extra}"), "x.toml", "x").err().unwrap_or_default();
        assert!(err("[[input]]
t = 2.0
[[input]]
t = 1.0
").contains("time order"));
        assert!(err("[[input]]
t = 0.0
throttle = 1.5
").contains("expected 0..1"));
        assert!(err("[[input]]
t = 0.0
throtle = 1.0
").contains("unknown field"));
        assert!(err("[[assert]]
name = \"a\"
metric = \"max\"
channel = \"sped\"
source = \"policy\"
").contains("no channel"));
        assert!(err("[[assert]]
name = \"a\"
metric = \"time\"
to = \"speed == 1\"
source = \"policy\"
").contains("expected CHANNEL"));
        assert!(err("[[assert]]
name = \"a\"
metric = \"time\"
").contains("source"));
        assert!(err("[[input]]
t = 0.0
lane = \"kerb\"
").contains("start.kerb"));
        assert!(parse(base, "y.toml", "y").err().unwrap_or_default().contains("file's name"));
    }

    #[test]
    fn smoothing_is_a_trailing_mean() {
        assert_eq!(smoothed(&[1.0, 3.0, 5.0, 7.0], 2), vec![1.0, 2.0, 4.0, 6.0]);
    }
}
