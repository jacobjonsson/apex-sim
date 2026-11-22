//! `cargo xtask sensitivity` (APE-436): which of the FF1600's parameters
//! move its lap time and handling targets, so we know which few to
//! measure.
//!
//! Every numeric parameter of the car, tire and wheel files the car's
//! provenance file covers (`data/provenance/ff1600_placeholder.toml`) is
//! scaled by `1 - step` and `1 + step` in turn, one at a time, and the
//! frozen headless cases rerun on each copy:
//!
//! - `chassis`: `chassis-rig --validation-only` (the validation table:
//!   mass, power, 0-100, lateral g, understeer gradient, braking...), ~2 s
//! - `lap`: `drive lap 3 --pace grip` at Zandvoort in the envelope's fixed
//!   conditions (Windows only: drive needs DirectInput to build): the robot
//!   plans at a fixed share of the car's own grip, its ramp-steer limit
//!   (APE-438), so a change of grip moves its pace and the lap with it
//! - `lap-fixed`: the same lap at the car's fixed reference pace (1.1 g),
//!   as the envelope drives it, for comparison: it sees power, mass, drag
//!   and gearing but hardly grip (APE-436)
//!
//! For each parameter and metric the elasticity is the metric's relative
//! change over the parameter's, `(m+ - m-) / (2 step m0)`: 1 means a 10 %
//! change moves the metric 10 %. Parameters are ranked by the lap time's
//! elasticity and by their largest over the validation targets, each with
//! its provenance kind, so the estimated ones that matter stand out.
//!
//! What a step scales: a non-zero float; each element of a numeric array
//! of up to four (`path[i]`); every element of a longer one (`path[*]`);
//! the last column of a table of rows (`path[*][-1]`: a curve's values,
//! not its axis, e.g. torque against rpm). Integers, booleans, zeros and
//! arrays of tables are listed as skipped: a relative step is undefined
//! or meaningless for them.
//!
//! The lap time is not a smooth function of a parameter: the robot's
//! decisions are discrete, and a small change can tip one of them. With
//! either rear tire's surface heat capacity or cold window 10 % down,
//! sector 1 is 35-44 ms quicker on every lap while the other sectors move
//! by at most 1 ms, and 10 % up moves nothing. So each parameter's lap
//! response is classified against a noise floor (`--lap-noise`, 0.05 s):
//! `noise` when neither side moves the lap past it, `monotone` when the two
//! sides move it in opposite directions, `not monotone` otherwise (both
//! faster or both slower, or one side alone past the floor: a step, not a
//! slope). Only monotone responses are ranked by their elasticity, and
//! only they count towards an estimate's score.
//!
//! Each run gets its own copy of the five files under
//! `out/sensitivity/work/<run>/data/` (the car naming its tire and wheel
//! copies by absolute path); runs go in parallel over `--jobs` workers.
//! `drive lap` always writes a replay (3.9 MB); only the base run's is kept.
//! Results: `out/sensitivity/sensitivity.md` (rankings) and
//! `sensitivity.json` (every parameter, run and metric).

use apex_vehicle::provenance::{self, Kind, Provenance};
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, Stdio};
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Instant;
use super::envelope::{self, flatten};
use super::{cargo, root, round, run_logged, tail};

const OUT: &str = "out/sensitivity";
const CASES: [&str; 3] = ["chassis", "lap", "lap-fixed"];
/// The lap metric the lap ranking is by.
const LAP_TIME: &str = "lap.best";
/// The same at the fixed pace.
const LAP_FIXED_TIME: &str = "lap_fixed.best";
/// The pace the robot planned the grip-paced lap at, g.
const LAP_PACE: &str = "lap.pace_g";
/// The chassis metrics the target ranking is over.
const TARGET_PREFIX: &str = "chassis.validation.";
/// The default lap-time noise floor, s: above the robot's discrete steps
/// (35-44 ms measured, see the module docs).
const LAP_NOISE_S: f64 = 0.05;

const USAGE: &str = "usage: cargo xtask sensitivity [--step F] [--cases CASE[,CASE]] [--kinds KIND[,KIND]|all]
                               [--only TEXT[,TEXT]] [--lap-noise S] [--jobs N] [--top N]

Scales each numeric FF1600 car, tire and wheel parameter by 1 -/+ step, one
at a time, reruns the headless cases and ranks the parameters by the
elasticity of the lap time and the validation targets (APE-436).

  --step F       relative step (default 0.1: -/+10 %)
  --cases LIST   chassis (chassis-rig validation table, ~2 s a run), lap
                 (drive lap 3 at Zandvoort, the robot's pace a share of the
                 car's grip; Windows only) and lap-fixed (the same at the
                 fixed 1.1 g, for comparison; Windows only). Default chassis
                 and lap on Windows, chassis elsewhere
  --kinds LIST   provenance kinds to sweep: reg, pub, inf, est, feel, model
                 (default all but model; `all` for every kind)
  --only LIST    sweep only parameters whose file:path or short name
                 (car:mass.mass, tire.f:lateral.pdy1...) contains one of these
  --lap-noise S  lap-time noise floor in s (default 0.05): the robot's
                 decisions move the lap in steps of up to ~0.045 s, so a
                 response is ranked only past this and monotone
  --jobs N       parallel runs (default: every core)
  --top N        rows per ranking in the Markdown (default 25)

Writes out/sensitivity/sensitivity.md and sensitivity.json; each run's files
and logs in out/sensitivity/work/<run>/. Exits 1 if the unperturbed run fails.";

#[derive(Debug)]
struct Options {
    step: f64,
    cases: Vec<String>,
    kinds: Vec<Kind>,
    only: Vec<String>,
    lap_noise: f64,
    jobs: usize,
    top: usize,
}

impl Options {
    fn parse(args: &[String]) -> Result<Self, String> {
        let mut o = Self {
            step: 0.1,
            cases: if cfg!(windows) { vec!["chassis".into(), "lap".into()] } else { vec!["chassis".into()] },
            kinds: Kind::ALL.into_iter().filter(|k| *k != Kind::Model).collect(),
            only: Vec::new(),
            lap_noise: LAP_NOISE_S,
            jobs: std::thread::available_parallelism().map_or(4, |n| n.get()),
            top: 25,
        };
        let mut it = args.iter();
        while let Some(a) = it.next() {
            let mut value = || it.next().ok_or_else(|| format!("{a} needs a value"));
            let list = |v: &str| v.split(',').map(str::trim).filter(|s| !s.is_empty()).map(String::from).collect::<Vec<_>>();
            match a.as_str() {
                "--step" => {
                    let v = value()?;
                    o.step = v.parse().map_err(|_| format!("--step {v}: not a number"))?;
                    if !(o.step > 0.0 && o.step < 1.0) {
                        return Err(format!("--step {v}: must be between 0 and 1 (0.1 is 10 %)"));
                    }
                }
                "--cases" => {
                    o.cases = list(value()?);
                    if let Some(c) = o.cases.iter().find(|c| !CASES.contains(&c.as_str())) {
                        return Err(format!("--cases: unknown case {c} (chassis, lap, lap-fixed)"));
                    }
                    if o.cases.is_empty() {
                        return Err("--cases: no case".into());
                    }
                }
                "--kinds" => {
                    let v = value()?;
                    o.kinds = if v == "all" {
                        Kind::ALL.to_vec()
                    } else {
                        list(v)
                            .iter()
                            .map(|k| Kind::ALL.into_iter().find(|x| x.label() == k).ok_or_else(|| format!("--kinds: unknown kind {k} (reg, pub, inf, est, feel, model)")))
                            .collect::<Result<_, _>>()?
                    };
                }
                "--only" => o.only = list(value()?),
                "--lap-noise" => {
                    let v = value()?;
                    o.lap_noise = v.parse().ok().filter(|s: &f64| *s >= 0.0 && s.is_finite()).ok_or_else(|| format!("--lap-noise {v}: not a time in s"))?;
                }
                "--jobs" => {
                    let v = value()?;
                    o.jobs = v.parse().ok().filter(|n| *n > 0).ok_or_else(|| format!("--jobs {v}: not a positive count"))?;
                }
                "--top" => {
                    let v = value()?;
                    o.top = v.parse().map_err(|_| format!("--top {v}: not a count"))?;
                }
                _ => return Err(format!("unknown argument {a}\n{USAGE}")),
            }
        }
        Ok(o)
    }
}

/// What a step scales in a leaf's value.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Scale {
    Scalar,
    Element(usize),
    Every,
    LastColumn,
}

/// One swept parameter.
#[derive(Debug, Clone)]
struct Param {
    file: String,
    /// Dotted key path.
    path: String,
    scale: Scale,
    kind: Kind,
    /// The value as written (an element's alone).
    value: String,
}

impl Param {
    fn name(&self) -> String {
        let suffix = match self.scale {
            Scale::Scalar => String::new(),
            Scale::Element(i) => format!("[{i}]"),
            Scale::Every => "[*]".into(),
            Scale::LastColumn => "[*][-1]".into(),
        };
        format!("{}:{}{suffix}", self.file, self.path)
    }

    /// The name with the file as `car`, `tire.f`, `wheel.r`...
    fn short(&self) -> String {
        short_name(&self.name())
    }
}

/// A `file:path` name with its file shortened ([`short_file`]).
fn short_name(name: &str) -> String {
    name.split_once(':').map_or_else(|| name.to_string(), |(f, p)| format!("{}:{p}", short_file(f)))
}

/// `cars/x.toml` -> `car`, `tires/x_front_y.toml` -> `tire.f`.
fn short_file(file: &str) -> String {
    let (dir, stem) = file.split_once('/').unwrap_or(("", file));
    let mut s = dir.strip_suffix('s').unwrap_or(dir).to_string();
    for (word, tag) in [("front", ".f"), ("rear", ".r")] {
        if stem.contains(word) {
            s.push_str(tag);
        }
    }
    if s.is_empty() { file.to_string() } else { s }
}

/// A leaf not swept, and why.
#[derive(Debug, Clone)]
struct Skipped {
    name: String,
    kind: Kind,
    value: String,
    why: &'static str,
}

/// The parameters a leaf gives, or why it gives none.
fn classify(file: &str, path: &str, kind: Kind, v: &toml::Value, params: &mut Vec<Param>, skipped: &mut Vec<Skipped>) {
    let mut skip = |name: String, value: String, why| skipped.push(Skipped { name, kind, value, why });
    let base = format!("{file}:{path}");
    let param = |scale, value: String| Param { file: file.into(), path: path.into(), scale, kind, value };
    let float = |v: &toml::Value| v.as_float().filter(|x| *x != 0.0);
    match v {
        toml::Value::Float(0.0) => skip(base, v.to_string(), "zero"),
        toml::Value::Float(_) => params.push(param(Scale::Scalar, v.to_string())),
        toml::Value::Integer(_) => skip(base, v.to_string(), "integer"),
        toml::Value::Boolean(_) => skip(base, v.to_string(), "boolean"),
        toml::Value::Array(a) if a.iter().any(toml::Value::is_table) => skip(base, "[...]".into(), "array of tables"),
        toml::Value::Array(a) if !a.is_empty() && a.iter().all(|r| r.as_array().is_some_and(|r| r.last().is_some_and(|x| float(x).is_some()))) => {
            params.push(param(Scale::LastColumn, format!("{} rows", a.len())));
        }
        toml::Value::Array(a) if a.len() <= 4 && a.iter().all(|x| x.is_float() || x.is_integer()) => {
            for (i, x) in a.iter().enumerate() {
                match x {
                    toml::Value::Float(f) if *f != 0.0 => params.push(param(Scale::Element(i), x.to_string())),
                    toml::Value::Float(_) => skip(format!("{base}[{i}]"), x.to_string(), "zero"),
                    _ => skip(format!("{base}[{i}]"), x.to_string(), "integer"),
                }
            }
        }
        toml::Value::Array(a) if a.iter().any(|x| float(x).is_some()) && a.iter().all(|x| x.is_float() || x.is_integer()) => {
            params.push(param(Scale::Every, format!("{} values", a.len())));
        }
        _ => skip(base, compact(v), "no non-zero float to scale"),
    }
}

fn compact(v: &toml::Value) -> String {
    let s = v.to_string();
    if s.len() > 40 { format!("{}...", &s[..s.floor_char_boundary(37)]) } else { s }
}

/// Multiplies the part of `table`'s value at `p` that the step scales.
fn scale(table: &mut toml::Table, p: &Param, factor: f64) -> Result<(), String> {
    let mut keys = p.path.split('.');
    let first = keys.next().unwrap_or_default();
    let mut v = table.get_mut(first).ok_or_else(|| format!("{}: no {first}", p.name()))?;
    for k in keys {
        v = v.get_mut(k).ok_or_else(|| format!("{}: no {k}", p.name()))?;
    }
    let mul = |x: &mut toml::Value| {
        if let toml::Value::Float(f) = x {
            *f *= factor;
        }
    };
    match (p.scale, v) {
        (Scale::Scalar, x @ toml::Value::Float(_)) => mul(x),
        (Scale::Element(i), toml::Value::Array(a)) if a.get(i).is_some_and(toml::Value::is_float) => mul(&mut a[i]),
        (Scale::Every, toml::Value::Array(a)) => a.iter_mut().for_each(mul),
        (Scale::LastColumn, toml::Value::Array(a)) => {
            for row in a {
                if let Some(x) = row.as_array_mut().and_then(|r| r.last_mut()) {
                    mul(x);
                }
            }
        }
        _ => return Err(format!("{}: not the value it was", p.name())),
    }
    Ok(())
}

/// The car file and the tire and wheel files it names.
struct Files {
    car: String,
    texts: BTreeMap<String, String>,
}

impl Files {
    fn load(data: &Path, prov: &Provenance) -> Result<Self, String> {
        let mut texts = BTreeMap::new();
        for f in &prov.files {
            let p = data.join(f);
            texts.insert(f.clone(), fs::read_to_string(&p).map_err(|e| format!("reading {}: {e}", p.display()))?);
        }
        Ok(Self { car: prov.car.clone(), texts })
    }

    /// Writes a copy of every file under `dir/data/`, `p` scaled by
    /// `factor` in its, the car naming its tire and wheel copies by
    /// absolute path.
    fn write(&self, dir: &Path, change: Option<(&Param, f64)>) -> Result<(), String> {
        let data = dir.join("data");
        for (file, text) in &self.texts {
            let mut table: toml::Table = text.parse().map_err(|e| format!("{file}: {e}"))?;
            if let Some((p, factor)) = change
                && &p.file == file
            {
                scale(&mut table, p, factor)?;
            }
            if *file == self.car {
                for axle in ["front", "rear"] {
                    for part in ["tire", "wheel"] {
                        if let Some(toml::Value::String(s)) = table.get_mut(axle).and_then(|a| a.get_mut(part)) {
                            *s = data.join(&*s).to_string_lossy().replace('\\', "/");
                        }
                    }
                }
            }
            let out = data.join(file);
            if let Some(parent) = out.parent() {
                fs::create_dir_all(parent).map_err(|e| format!("creating {}: {e}", parent.display()))?;
            }
            let text = toml::to_string(&table).map_err(|e| format!("{file}: {e}"))?;
            fs::write(&out, text).map_err(|e| format!("writing {}: {e}", out.display()))?;
        }
        Ok(())
    }
}

#[derive(Debug)]
struct Exes {
    chassis: Option<PathBuf>,
    drive: Option<PathBuf>,
}

fn build(cases: &[String], log: &str) -> Result<Exes, String> {
    let chassis = cases.iter().any(|c| c == "chassis");
    let lap = cases.iter().any(|c| c.starts_with("lap"));
    let mut cmd = cargo();
    cmd.args(["build", "--release", "--message-format=json-render-diagnostics"]);
    if chassis {
        cmd.args(["-p", "apex-chassis-rig"]);
    }
    if lap {
        cmd.args(["-p", "apex-drive"]);
    }
    let out = cmd.stdin(Stdio::null()).stderr(Stdio::piped()).output().map_err(|e| format!("could not start cargo: {e}"))?;
    let stderr = String::from_utf8_lossy(&out.stderr).to_string();
    let _ = fs::write(log, &stderr);
    if !out.status.success() {
        return Err(tail(&stderr.lines().map(str::to_string).collect::<Vec<_>>(), 30));
    }
    let exe = |name: &str| {
        String::from_utf8_lossy(&out.stdout)
            .lines()
            .filter_map(|l| serde_json::from_str::<Value>(l).ok())
            .filter(|m| m["reason"] == "compiler-artifact" && m["target"]["name"] == name)
            .find_map(|m| m["executable"].as_str().map(PathBuf::from))
    };
    let e = Exes { chassis: exe("chassis-rig"), drive: exe("drive") };
    if (chassis && e.chassis.is_none()) || (lap && e.drive.is_none()) {
        return Err(format!("an executable is missing from the build (log: {log})"));
    }
    Ok(e)
}

/// One run: the base (no change) or a parameter at one factor.
#[derive(Debug, Clone, Copy)]
struct Job {
    param: Option<usize>,
    factor: f64,
}

#[derive(Debug, Default)]
struct RunResult {
    metrics: BTreeMap<String, f64>,
    /// Case and what went wrong.
    failures: Vec<String>,
    seconds: f64,
}

fn run_job(job: Job, id: &str, files: &Files, params: &[Param], exes: &Exes, cases: &[String]) -> RunResult {
    let t = Instant::now();
    let mut r = RunResult::default();
    let dir = root().join(OUT).join("work").join(id);
    let _ = fs::remove_dir_all(&dir);
    if let Err(e) = files.write(&dir, job.param.map(|i| (&params[i], job.factor))) {
        r.failures.push(format!("files: {e}"));
        return r;
    }
    for case in cases {
        let summary = dir.join(format!("{case}.json"));
        let log = dir.join(format!("{case}.log"));
        let mut cmd = match case.as_str() {
            "chassis" => {
                let mut c = Command::new(exes.chassis.as_deref().unwrap_or(Path::new("chassis-rig")));
                // chassis-rig reads data/ from its working directory, and
                // finds the car's validation targets by its relative name.
                c.current_dir(&dir).arg(&files.car).arg(dir.join("chassis-out")).arg("--validation-only").arg("--summary").arg(&summary);
                c
            }
            _ => {
                let mut c = Command::new(exes.drive.as_deref().unwrap_or(Path::new("drive")));
                let (laps, air, road) = (envelope::LAPS.to_string(), envelope::AIR_C.to_string(), envelope::ROAD_C.to_string());
                c.current_dir(root())
                    .args(["lap", &laps, "--car"])
                    .arg(dir.join("data").join(&files.car))
                    .args(["--track", envelope::TRACK, "--ambient", &air, "--track-temp", &road, "--record"])
                    .arg(dir.join(format!("{case}.replay")))
                    .arg("--summary")
                    .arg(&summary);
                if case == "lap" {
                    c.args(["--pace", "grip"]);
                }
                c
            }
        };
        let _ = fs::remove_file(&summary);
        let ok = run_logged(&mut cmd, &log.to_string_lossy());
        if case != "chassis" && job.param.is_some() {
            // Nothing reads a perturbed run's replay; 785 of them are ~3 GB.
            let _ = fs::remove_file(dir.join(format!("{case}.replay")));
        }
        let doc = fs::read_to_string(&summary).ok().and_then(|s| serde_json::from_str::<Value>(&s).ok());
        match doc {
            Some(doc) => {
                r.metrics.extend(case_metrics(case, &doc));
                if !ok && case != "chassis" {
                    r.failures.push(format!("{case}: {} (log {})", last_line(&log), log.display()));
                }
            }
            None => r.failures.push(format!("{case}: no summary, {} (log {})", last_line(&log), log.display())),
        }
    }
    r.seconds = t.elapsed().as_secs_f64();
    r
}

/// A case's finite metrics from its summary, as the envelope names them
/// (`chassis.validation...`, `lap.best`...), a `lap-fixed` run's as
/// `lap_fixed.`, with the pace a lap's robot planned at (`lap.pace_g`).
fn case_metrics(case: &str, doc: &Value) -> Vec<(String, f64)> {
    let (kind, prefix) = if case == "chassis" { ("chassis", "chassis".to_string()) } else { ("lap", case.replace('-', "_")) };
    let mut v: Vec<(String, f64)> = flatten(kind, doc)
        .into_iter()
        .filter_map(|(name, e)| {
            let name = name.strip_prefix(kind).map_or_else(|| name.clone(), |rest| format!("{prefix}{rest}"));
            e.value.filter(|v| v.is_finite()).map(|v| (name, v))
        })
        .collect();
    if kind == "lap"
        && let Some(g) = doc["sessions"][0]["robot_pace_g"].as_f64()
    {
        v.push((format!("{prefix}.pace_g"), g));
    }
    v
}

/// A run's log's last line, its error when it failed: often the car
/// refusing a changed value that must agree with others (the steering
/// ratio with the rack and tie rods, the fuel with the tank).
fn last_line(log: &Path) -> String {
    let text = fs::read_to_string(log).unwrap_or_default();
    let line = text.lines().rev().map(str::trim).find(|l| !l.is_empty()).unwrap_or("exited non-zero");
    // The car file's path is in the run's folder, named above already.
    let line = line.rsplit_once(".toml: ").map_or(line, |(_, rest)| rest);
    line.strip_prefix("drive: ").unwrap_or(line).to_string()
}

/// A metric's elasticity from the base and the two runs: central when
/// both are there, one-sided when one is missing.
fn elasticity(base: f64, minus: Option<f64>, plus: Option<f64>, step: f64) -> Option<f64> {
    if base == 0.0 || !base.is_finite() {
        return None;
    }
    let e = match (minus, plus) {
        (Some(m), Some(p)) => (p - m) / (2.0 * step * base),
        (None, Some(p)) => (p - base) / (step * base),
        (Some(m), None) => (base - m) / (step * base),
        (None, None) => return None,
    };
    e.is_finite().then_some(e)
}

/// How the lap time answers a parameter's two steps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Response {
    /// Neither side moves the lap past the noise floor.
    Noise,
    /// Past the floor, the two sides in opposite directions: a slope.
    Monotone,
    /// Past the floor, but both sides the same way or one side alone: a
    /// step of the robot's, not a slope.
    NotMonotone,
}

impl Response {
    fn label(self) -> &'static str {
        match self {
            Self::Noise => "noise",
            Self::Monotone => "monotone",
            Self::NotMonotone => "not monotone",
        }
    }
}

/// The lap response from its changes at `1 - step` and `1 + step` (s, run
/// minus base) and the noise floor; `None` when a side has no lap time.
fn response(minus: Option<f64>, plus: Option<f64>, noise: f64) -> Option<Response> {
    let (m, p) = (minus?, plus?);
    Some(if m.abs() < noise && p.abs() < noise {
        Response::Noise
    } else if m.abs() >= noise && p.abs() >= noise && m.signum() != p.signum() {
        Response::Monotone
    } else {
        Response::NotMonotone
    })
}

/// One parameter's results.
#[derive(Debug)]
struct Swept {
    param: Param,
    minus: RunResult,
    plus: RunResult,
    /// Metric -> elasticity.
    elasticities: BTreeMap<String, f64>,
    /// How the lap time answers, when the lap case ran.
    lap_response: Option<Response>,
}

impl Swept {
    /// The lap time's elasticity, whatever its response.
    fn lap_raw(&self) -> Option<f64> {
        self.elasticities.get(LAP_TIME).copied()
    }

    /// The lap time's elasticity when the response is a slope past the
    /// noise floor; noise and robot steps rank nothing.
    fn lap(&self) -> Option<f64> {
        self.lap_raw().filter(|_| self.lap_response == Some(Response::Monotone))
    }

    /// The largest |elasticity| over the validation targets, and which.
    fn target(&self) -> Option<(&str, f64)> {
        self.elasticities
            .iter()
            .filter(|(k, _)| k.starts_with(TARGET_PREFIX))
            .map(|(k, e)| (k.as_str(), *e))
            .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
    }

    /// Lap and target score together: the larger of the two.
    fn score(&self) -> f64 {
        self.lap().map_or(0.0, f64::abs).max(self.target().map_or(0.0, |t| t.1.abs()))
    }
}

pub(crate) fn main(args: &[String]) -> ExitCode {
    if args.iter().any(|a| a == "--help" || a == "-h") {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    let o = match Options::parse(args) {
        Ok(o) => o,
        Err(e) => {
            eprintln!("xtask sensitivity: {e}");
            return ExitCode::from(2);
        }
    };
    match run(&o) {
        Ok(code) => code,
        Err(e) => {
            eprintln!("xtask sensitivity: {e}");
            ExitCode::FAILURE
        }
    }
}

fn run(o: &Options) -> Result<ExitCode, String> {
    let t0 = Instant::now();
    let root = root();
    let data = root.join("data");
    let out = root.join(OUT);
    fs::create_dir_all(&out).map_err(|e| format!("creating {}: {e}", out.display()))?;
    let _ = fs::remove_dir_all(out.join("work"));

    let prov = Provenance::for_car(&data, envelope::CAR).ok_or_else(|| format!("{} has no provenance file", envelope::CAR))??;
    let files = Files::load(&data, &prov)?;
    let audit = provenance::audit(&data, prov)?;
    let mut params = Vec::new();
    let mut skipped = Vec::new();
    let mut by_kind = 0;
    for r in &audit.resolved {
        let kind = audit.kind_of(r);
        let name = format!("{}:{}", r.leaf.file, r.leaf.path);
        let short = short_name(&name);
        if !o.kinds.contains(&kind) || (!o.only.is_empty() && !o.only.iter().any(|s| name.contains(s.as_str()) || short.contains(s.as_str()))) {
            by_kind += 1;
            continue;
        }
        let table: toml::Table = files.texts[&r.leaf.file].parse().map_err(|e| format!("{}: {e}", r.leaf.file))?;
        let mut v = &toml::Value::Table(table.clone());
        for k in r.leaf.path.split('.') {
            v = v.get(k).ok_or_else(|| format!("{name}: not found"))?;
        }
        classify(&r.leaf.file, &r.leaf.path, kind, v, &mut params, &mut skipped);
    }
    println!(
        "xtask sensitivity: {} parameters to sweep at -/+{}% ({} runs of {}), {} skipped, {} filtered out",
        params.len(),
        o.step * 100.0,
        2 * params.len() + 1,
        o.cases.join(" + "),
        skipped.len(),
        by_kind
    );
    if !cfg!(windows) && o.cases.iter().any(|c| c == "lap") {
        return Err("the lap case needs Windows (drive needs DirectInput to build)".into());
    }

    let log = out.join("build.log").to_string_lossy().to_string();
    let exes = build(&o.cases, &log)?;

    let mut jobs = vec![Job { param: None, factor: 1.0 }];
    for i in 0..params.len() {
        jobs.push(Job { param: Some(i), factor: 1.0 - o.step });
        jobs.push(Job { param: Some(i), factor: 1.0 + o.step });
    }
    let id = |j: &Job| match j.param {
        None => "base".to_string(),
        Some(i) => format!("{i:04}{}", if j.factor < 1.0 { "-" } else { "+" }),
    };
    let next = AtomicUsize::new(0);
    let done = AtomicUsize::new(0);
    let results: Mutex<Vec<Option<RunResult>>> = Mutex::new((0..jobs.len()).map(|_| None).collect());
    std::thread::scope(|s| {
        for _ in 0..o.jobs.min(jobs.len()) {
            s.spawn(|| {
                loop {
                    let k = next.fetch_add(1, Ordering::Relaxed);
                    let Some(job) = jobs.get(k) else { break };
                    let r = run_job(*job, &id(job), &files, &params, &exes, &o.cases);
                    let n = done.fetch_add(1, Ordering::Relaxed) + 1;
                    let what = job.param.map_or_else(|| "base".to_string(), |i| format!("{} x{}", params[i].name(), job.factor));
                    let status = if r.failures.is_empty() { "ok".to_string() } else { format!("FAILED: {}", r.failures.join("; ")) };
                    println!("  [{n}/{}] {what}: {status} ({:.1} s)", jobs.len(), r.seconds);
                    if let Ok(mut v) = results.lock() {
                        v[k] = Some(r);
                    }
                }
            });
        }
    });
    let mut results: Vec<RunResult> = results.into_inner().map_err(|_| "a worker panicked")?.into_iter().map(Option::unwrap_or_default).collect();
    let base = std::mem::take(&mut results[0]);
    if !base.failures.is_empty() {
        eprintln!("xtask sensitivity: the unperturbed run failed: {}", base.failures.join("; "));
        return Ok(ExitCode::FAILURE);
    }

    let mut swept = Vec::new();
    let mut rest = results.into_iter().skip(1);
    for param in params {
        let (minus, plus) = (rest.next().unwrap_or_default(), rest.next().unwrap_or_default());
        let elasticities = base
            .metrics
            .iter()
            .filter_map(|(k, b)| elasticity(*b, minus.metrics.get(k).copied(), plus.metrics.get(k).copied(), o.step).map(|e| (k.clone(), e)))
            .collect();
        let lap_response = base.metrics.get(LAP_TIME).and_then(|b| {
            let delta = |r: &RunResult| r.metrics.get(LAP_TIME).map(|t| t - b);
            response(delta(&minus), delta(&plus), o.lap_noise)
        });
        swept.push(Swept { param, minus, plus, elasticities, lap_response });
    }

    let md = markdown(o, &base, &swept, &skipped, t0.elapsed().as_secs_f64());
    let json = report_json(o, &base, &swept, &skipped);
    let (md_path, json_path) = (out.join("sensitivity.md"), out.join("sensitivity.json"));
    fs::write(&md_path, &md).map_err(|e| format!("writing {}: {e}", md_path.display()))?;
    fs::write(&json_path, serde_json::to_string_pretty(&json).unwrap_or_default()).map_err(|e| format!("writing {}: {e}", json_path.display()))?;
    let failed = swept.iter().filter(|s| !s.minus.failures.is_empty() || !s.plus.failures.is_empty()).count();
    println!("xtask sensitivity: {} parameters in {:.0} s, {failed} with a failed run", swept.len(), t0.elapsed().as_secs_f64());
    println!("  {}\n  {}", md_path.display(), json_path.display());
    Ok(ExitCode::SUCCESS)
}

fn fmt_e(e: Option<f64>) -> String {
    e.map_or_else(|| "-".into(), |e| format!("{e:+.3}"))
}

fn markdown(o: &Options, base: &RunResult, swept: &[Swept], skipped: &[Skipped], seconds: f64) -> String {
    let mut s = String::new();
    let kinds: Vec<_> = o.kinds.iter().map(|k| k.label()).collect();
    let _ = writeln!(s, "# FF1600 parameter sensitivity (APE-436)\n");
    let _ = writeln!(
        s,
        "{} parameters ({}) scaled by -/+{}% one at a time; cases: {}{}. Elasticity: the metric's relative change over the parameter's \
         (1 = a 10 % change moves the metric 10 %). {} leaves skipped. {:.0} s.\n",
        swept.len(),
        kinds.join(", "),
        o.step * 100.0,
        o.cases.join(", "),
        if o.only.is_empty() { String::new() } else { format!("; only {}", o.only.join(", ")) },
        skipped.len(),
        seconds
    );
    let mut counts: BTreeMap<Kind, usize> = BTreeMap::new();
    for p in swept {
        *counts.entry(p.param.kind).or_default() += 1;
    }
    let _ = writeln!(s, "Files: `car` {}, `tire.f`/`tire.r` and `wheel.f`/`wheel.r` the front and rear tire and wheel files it names.\n", envelope::CAR);
    let _ = writeln!(s, "Swept by kind: {}.\n", counts.iter().map(|(k, n)| format!("{} {n}", k.label())).collect::<Vec<_>>().join(", "));
    let failed: Vec<_> = swept.iter().filter(|p| !p.minus.failures.is_empty() || !p.plus.failures.is_empty()).collect();
    if !failed.is_empty() {
        let _ = writeln!(s, "**{} parameters with a failed run** (elasticity one-sided or missing):\n", failed.len());
        for p in &failed {
            let _ = writeln!(s, "- `{}`: {}", p.param.name(), p.minus.failures.iter().chain(&p.plus.failures).cloned().collect::<Vec<_>>().join("; "));
        }
        let _ = writeln!(s);
    }

    let row = |p: &Swept, cells: String| format!("| `{}` | {} | {} | {cells} |", p.param.short(), p.param.kind.label(), p.param.value);
    if let Some(lap) = base.metrics.get(LAP_TIME) {
        let delta = |key: &str, r: &RunResult, digits: usize| match (base.metrics.get(key), r.metrics.get(key)) {
            (Some(b), Some(t)) => format!("{:+.digits$}", t - b),
            _ => "-".into(),
        };
        let at = |r: &RunResult| delta(LAP_TIME, r, 3);
        let fixed = base.metrics.contains_key(LAP_FIXED_TIME);
        let count = |r: Response| swept.iter().filter(|p| p.lap_response == Some(r)).count();
        let mut v: Vec<_> = swept.iter().filter(|p| p.lap().is_some()).collect();
        v.sort_by(|a, b| b.lap().map_or(0.0, f64::abs).total_cmp(&a.lap().map_or(0.0, f64::abs)));
        let pace = base.metrics.get(LAP_PACE).map_or_else(String::new, |g| format!(" (base {g:.4} g)"));
        let _ = writeln!(
            s,
            "## By lap time\n\nThe robot plans its corners and braking at a fixed share of the car's own grip (`drive lap --pace grip`: \
             0.832 of its ramp-steer limit{pace}, APE-438), so a parameter that changes the grip changes the robot's pace and the lap \
             with it, as power, mass, drag and gearing do. The grip is chassis-rig's steady limit at 72 km/h: what moves only the \
             transient or the high-speed balance moves the pace little.{}\n\nBest of {} laps at {}: {lap:.3} s. Noise floor {:.3} s (`--lap-noise`): the robot's discrete decisions move the \
             lap in steps of up to ~0.045 s. Of {} parameters, {} move the lap past it both ways in opposite directions (ranked here), \
             {} not monotone (listed below), {} within the noise.\n",
            if fixed { " The last column is the same lap at the fixed 1.1 g (`lap-fixed`, the envelope's), for comparison." } else { "" },
            envelope::LAPS,
            envelope::TRACK,
            o.lap_noise,
            swept.iter().filter(|p| p.lap_response.is_some()).count(),
            count(Response::Monotone),
            count(Response::NotMonotone),
            count(Response::Noise),
        );
        let _ = writeln!(
            s,
            "| # | Parameter | Kind | Value | Elasticity | Lap time at -{0}% / +{0}% (s) | Pace (g) |{1}\n|---|---|---|---|---|---|---|{2}",
            o.step * 100.0,
            if fixed { " Fixed pace (s) |" } else { "" },
            if fixed { "---|" } else { "" }
        );
        for (i, p) in v.iter().take(o.top).enumerate() {
            let mut cells = format!("{} | {} / {} | {} / {}", fmt_e(p.lap()), at(&p.minus), at(&p.plus), delta(LAP_PACE, &p.minus, 4), delta(LAP_PACE, &p.plus, 4));
            if fixed {
                let _ = write!(cells, " | {} / {}", delta(LAP_FIXED_TIME, &p.minus, 3), delta(LAP_FIXED_TIME, &p.plus, 3));
            }
            let _ = writeln!(s, "| {} {}", i + 1, row(p, cells));
        }
        let _ = writeln!(s);
        let mut odd: Vec<_> = swept.iter().filter(|p| p.lap_response == Some(Response::NotMonotone)).collect();
        if !odd.is_empty() {
            let big = |p: &Swept| [&p.minus, &p.plus].iter().filter_map(|r| r.metrics.get(LAP_TIME)).map(|t| (t - lap).abs()).fold(0.0, f64::max);
            odd.sort_by(|a, b| big(b).total_cmp(&big(a)));
            let _ = writeln!(
                s,
                "### Not monotone\n\nPast the floor, but both sides move the lap the same way or one side alone: an optimum (both \
                 slower, e.g. a gear ratio set where it is best), a robot step, or a real effect with one on top. Not ranked; worth a \
                 look with `--step` or `--only`.\n"
            );
            let _ = writeln!(s, "| Parameter | Kind | Value | Lap time at -{0}% / +{0}% (s) |\n|---|---|---|---|", o.step * 100.0);
            for p in odd.iter().take(o.top) {
                let _ = writeln!(s, "| `{}` | {} | {} | {} / {} |", p.param.short(), p.param.kind.label(), p.param.value, at(&p.minus), at(&p.plus));
            }
            let _ = writeln!(s);
        }
    }

    let mut v: Vec<_> = swept.iter().filter(|p| p.target().is_some()).collect();
    v.sort_by(|a, b| b.target().map_or(0.0, |t| t.1.abs()).total_cmp(&a.target().map_or(0.0, |t| t.1.abs())));
    if !v.is_empty() {
        let _ = writeln!(s, "## By the validation targets\n\nEach parameter's largest elasticity over chassis-rig's validation table.\n");
        let _ = writeln!(s, "| # | Parameter | Kind | Value | Largest elasticity | Of |\n|---|---|---|---|---|---|");
        for (i, p) in v.iter().take(o.top).enumerate() {
            let (m, e) = p.target().unwrap_or(("-", 0.0));
            let _ = writeln!(s, "| {} {}", i + 1, row(p, format!("{e:+.3} | {}", m.trim_start_matches(TARGET_PREFIX))));
        }
        let _ = writeln!(s);

        let metrics: Vec<&String> = base.metrics.keys().filter(|k| k.starts_with(TARGET_PREFIX)).collect();
        let _ = writeln!(s, "## Each target's top five\n\n| Target | Base | Top parameters (elasticity) |\n|---|---|---|");
        for m in metrics {
            let mut by: Vec<_> = swept.iter().filter_map(|p| p.elasticities.get(m).map(|e| (p, *e))).filter(|(_, e)| *e != 0.0).collect();
            by.sort_by(|a, b| b.1.abs().total_cmp(&a.1.abs()));
            let top: Vec<_> = by.iter().take(5).map(|(p, e)| format!("`{}` {e:+.2}", p.param.short())).collect();
            let _ = writeln!(s, "| {} | {} | {} |", m.trim_start_matches(TARGET_PREFIX), round(base.metrics[m], 4), if top.is_empty() { "-".into() } else { top.join(", ") });
        }
        let _ = writeln!(s);
    }

    let mut est: Vec<_> = swept.iter().filter(|p| p.param.kind == Kind::Est && p.score() > 0.0).collect();
    est.sort_by(|a, b| b.score().total_cmp(&a.score()));
    if !est.is_empty() {
        let _ = writeln!(s, "## Estimates to measure first\n\nThe `est` parameters by the larger of their lap-time and largest target elasticity.\n");
        let _ = writeln!(s, "| # | Parameter | Value | Score | Lap time | Largest target |\n|---|---|---|---|---|---|");
        for (i, p) in est.iter().take(o.top).enumerate() {
            let t = p.target().map_or_else(|| "-".into(), |(m, e)| format!("{e:+.3} {}", m.trim_start_matches(TARGET_PREFIX)));
            let _ = writeln!(s, "| {} | `{}` | {} | {:.3} | {} | {t} |", i + 1, p.param.short(), p.param.value, p.score(), fmt_e(p.lap()));
        }
        let _ = writeln!(s);
    }

    let mut why: BTreeMap<&str, Vec<&Skipped>> = BTreeMap::new();
    for k in skipped {
        why.entry(k.why).or_default().push(k);
    }
    let _ = writeln!(s, "## Skipped\n");
    for (w, v) in &why {
        let _ = writeln!(s, "- {w} ({}): {}", v.len(), v.iter().map(|k| format!("`{}`", short_name(&k.name))).collect::<Vec<_>>().join(", "));
    }
    s
}

fn report_json(o: &Options, base: &RunResult, swept: &[Swept], skipped: &[Skipped]) -> Value {
    let params: Vec<Value> = swept
        .iter()
        .map(|p| {
            let metrics: serde_json::Map<String, Value> = base
                .metrics
                .iter()
                .map(|(k, b)| {
                    (
                        k.clone(),
                        json!({ "base": b, "minus": p.minus.metrics.get(k), "plus": p.plus.metrics.get(k), "elasticity": p.elasticities.get(k) }),
                    )
                })
                .collect();
            json!({
                "name": p.param.name(),
                "file": p.param.file,
                "path": p.param.path,
                "kind": p.param.kind.label(),
                "value": p.param.value,
                "lap_elasticity": p.lap_raw(),
                "lap_response": p.lap_response.map(Response::label),
                "target": p.target().map(|(m, e)| json!({ "metric": m, "elasticity": e })),
                "score": p.score(),
                "failures": p.minus.failures.iter().chain(&p.plus.failures).collect::<Vec<_>>(),
                "metrics": metrics,
            })
        })
        .collect();
    json!({
        "issue": "APE-436",
        "lap_pace": "grip: 0.832 of the car's ramp-steer limit (APE-438)",
        "car": envelope::CAR,
        "step": o.step,
        "cases": o.cases,
        "kinds": o.kinds.iter().map(|k| k.label()).collect::<Vec<_>>(),
        "only": o.only,
        "lap_noise_s": o.lap_noise,
        "base": base.metrics,
        "parameters": params,
        "skipped": skipped.iter().map(|k| json!({ "name": k.name, "kind": k.kind.label(), "value": k.value, "why": k.why })).collect::<Vec<_>>(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sweep(text: &str) -> (Vec<Param>, Vec<Skipped>) {
        let table: toml::Table = text.parse().unwrap();
        let (mut params, mut skipped) = (Vec::new(), Vec::new());
        for leaf in provenance::leaves("f.toml", text).unwrap() {
            let mut v = &toml::Value::Table(table.clone());
            for k in leaf.path.split('.') {
                v = v.get(k).unwrap();
            }
            classify("f.toml", &leaf.path, Kind::Est, v, &mut params, &mut skipped);
        }
        (params, skipped)
    }

    const TEXT: &str = "mass = 500.0\nzero = 0.0\nn = 4\nflag = true\nname = \"x\"\n[a]\nv = [1.0, 0.0, 2]\nlong = [1.0, 2.0, 3.0, 4.0, 5.0]\ncurve = [[1000.0, 100.0], [2000.0, 120.0]]\nt = [{ load = 1.0, source = \"s\" }]\n";

    #[test]
    fn classifies_what_a_relative_step_can_scale() {
        let (params, skipped) = sweep(TEXT);
        let names: Vec<_> = params.iter().map(Param::name).collect();
        assert_eq!(names, ["f.toml:a.curve[*][-1]", "f.toml:a.long[*]", "f.toml:a.v[0]", "f.toml:mass"]);
        let why: Vec<_> = skipped.iter().map(|k| (k.name.as_str(), k.why)).collect();
        assert_eq!(
            why,
            [
                ("f.toml:a.t", "array of tables"),
                ("f.toml:a.v[1]", "zero"),
                ("f.toml:a.v[2]", "integer"),
                ("f.toml:flag", "boolean"),
                ("f.toml:n", "integer"),
                ("f.toml:zero", "zero")
            ]
        );
    }

    #[test]
    fn scales_only_the_swept_part() {
        let (params, _) = sweep(TEXT);
        let mut t: toml::Table = TEXT.parse().unwrap();
        for p in &params {
            scale(&mut t, p, 1.1).unwrap();
        }
        let f = |v: &toml::Value| v.as_float().unwrap();
        assert!((f(&t["mass"]) - 550.0).abs() < 1e-9);
        let a = &t["a"];
        assert!((f(&a["v"][0]) - 1.1).abs() < 1e-12);
        assert_eq!(a["v"][2].as_integer(), Some(2));
        assert!((f(&a["long"][4]) - 5.5).abs() < 1e-12);
        assert_eq!(f(&a["curve"][1][0]), 2000.0);
        assert!((f(&a["curve"][1][1]) - 132.0).abs() < 1e-9);
    }

    #[test]
    fn lap_responses_against_the_noise_floor() {
        let r = |m, p| response(Some(m), Some(p), 0.05).unwrap();
        // Within the floor either way.
        assert_eq!(r(-0.03, 0.04), Response::Noise);
        // A slope: past the floor, opposite ways.
        assert_eq!(r(-0.2, 0.18), Response::Monotone);
        // The robot step measured on the rear tires: one side alone.
        assert_eq!(r(-0.06, 0.0), Response::NotMonotone);
        // Both sides faster.
        assert_eq!(r(-0.1, -0.08), Response::NotMonotone);
        assert_eq!(response(None, Some(0.1), 0.05), None);
    }

    #[test]
    fn lap_cases_name_their_metrics_and_pace() {
        let doc = json!({ "sessions": [{ "valid": 3, "best_s": 121.1, "robot_pace_g": 1.1, "laps": [] }] });
        let names = |case| case_metrics(case, &doc).into_iter().collect::<BTreeMap<_, _>>();
        let grip = names("lap");
        assert_eq!(grip.get(LAP_TIME), Some(&121.1));
        assert_eq!(grip.get(LAP_PACE), Some(&1.1));
        let fixed = names("lap-fixed");
        assert_eq!(fixed.get(LAP_FIXED_TIME), Some(&121.1));
        assert!(fixed.keys().all(|k| k.starts_with("lap_fixed.")), "{fixed:?}");
    }

    #[test]
    fn short_file_names() {
        assert_eq!(short_file("cars/ff1600_placeholder.toml"), "car");
        assert_eq!(short_file("tires/ff1600_front_placeholder.toml"), "tire.f");
        assert_eq!(short_file("wheels/ff1600_rear_placeholder.toml"), "wheel.r");
    }

    #[test]
    fn elasticity_central_then_one_sided() {
        assert_eq!(elasticity(100.0, Some(95.0), Some(105.0), 0.1), Some(0.5));
        assert_eq!(elasticity(100.0, None, Some(110.0), 0.1).map(|e| round(e, 9)), Some(1.0));
        assert_eq!(elasticity(100.0, Some(90.0), None, 0.1).map(|e| round(e, 9)), Some(1.0));
        assert_eq!(elasticity(0.0, Some(1.0), Some(2.0), 0.1), None);
        assert_eq!(elasticity(1.0, None, None, 0.1), None);
    }

    #[test]
    fn the_car_names_its_copies_and_the_rest_round_trips() {
        let dir = std::env::temp_dir().join(format!("apex-sensitivity-{}", std::process::id()));
        let data = root().join("data");
        let prov = Provenance::for_car(&data, envelope::CAR).unwrap().unwrap();
        let files = Files::load(&data, &prov).unwrap();
        files.write(&dir, None).unwrap();
        let car: toml::Table = fs::read_to_string(dir.join("data").join(envelope::CAR)).unwrap().parse().unwrap();
        let tire = car["front"]["tire"].as_str().unwrap();
        assert!(Path::new(tire).is_absolute() && tire.starts_with(&*dir.to_string_lossy().replace('\\', "/")), "{tire}");
        let mut copy = apex_vehicle::CarDefinition::load(&dir.join("data"), envelope::CAR).unwrap();
        let orig = apex_vehicle::CarDefinition::load(&data, envelope::CAR).unwrap();
        copy.params.front.tire.clone_from(&orig.params.front.tire);
        copy.params.front.wheel.clone_from(&orig.params.front.wheel);
        copy.params.rear.tire.clone_from(&orig.params.rear.tire);
        copy.params.rear.wheel.clone_from(&orig.params.rear.wheel);
        assert_eq!(format!("{:?}", copy.params), format!("{:?}", orig.params));
        assert_eq!(format!("{:?}", copy.front_wheel), format!("{:?}", orig.front_wheel));
        assert_eq!(format!("{:?}", copy.rear_tire), format!("{:?}", orig.rear_tire));
        let _ = fs::remove_dir_all(&dir);
    }
}
