use apex_vehicle::provenance::{self, Kind, Provenance};
use serde::Deserialize;
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, Stdio};
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Instant;
use super::car::{self, CarSpec};
use super::envelope::{self, flatten};
use super::{cargo, root, round, run_logged, tail};

const OUT: &str = "out/sensitivity";
const CASES: [&str; 3] = ["chassis", "lap", "lap-fixed"];
const LAP_TIME: &str = "lap.best";
const LAP_FIXED_TIME: &str = "lap_fixed.best";
const LAP_PACE: &str = "lap.pace_g";
const TARGET_PREFIX: &str = "chassis.validation.";
const LAP_NOISE_S: f64 = 0.05;
const ZERO_UNSTEPPED: &str = "zero, with no step in the car's data/sensitivity/<id>_zero_steps.toml";

fn zero_steps_path(id: &str) -> String {
    format!("sensitivity/{id}_zero_steps.toml")
}

const USAGE: &str = "usage: cargo xtask sensitivity [--car ID] [--step F] [--cases CASE[,CASE]] [--kinds KIND[,KIND]|all]
                               [--only TEXT[,TEXT]] [--lap-noise S] [--jobs N] [--top N]

Scales each numeric car, tire and wheel parameter of a car (its provenance
file's) by 1 -/+ step, one at a time, reruns the headless cases and ranks
the parameters by the elasticity of the lap time and the validation targets
(APE-436). Parameters set to zero are moved by the absolute step given for
them in data/sensitivity/<ID>_zero_steps.toml and ranked apart, per step in
each metric's units (APE-437); the other zeros are listed as skipped.

  --car ID       the car (its file's name without _placeholder; default
                 ff1600); laps at its reference's track (Zandvoort without one)
  --step F       relative step (default 0.1: -/+10 %)
  --cases LIST   chassis (chassis-rig validation table, ~2 s a run), lap
                 (drive lap 3 at the car's track, the robot's pace a share of the
                 car's grip) and lap-fixed (the same at the fixed 1.1 g,
                 for comparison). Default chassis and lap
  --kinds LIST   provenance kinds to sweep: reg, pub, inf, est, feel, model
                 (default all but model; `all` for every kind)
  --only LIST    sweep only parameters whose file:path or short name
                 (car:mass.mass, tire.f:lateral.pdy1...) contains one of these
  --lap-noise S  lap-time noise floor in s (default 0.05): the robot's
                 decisions move the lap in steps of up to ~0.045 s, so a
                 response is ranked only past this and monotone
  --jobs N       parallel runs (default: every core)
  --top N        rows per ranking in the Markdown (default 25)

Writes out/sensitivity/<ID>/sensitivity.md and sensitivity.json; each run's
files and logs in out/sensitivity/<ID>/work/<run>/. Exits 1 if the
unperturbed run fails.";

#[derive(Debug)]
struct Options {
    spec: CarSpec,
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
        let (id, args) = car::parse_car(args)?;
        let mut o = Self {
            spec: CarSpec { id, ..CarSpec::default() },
            step: 0.1,
            cases: vec!["chassis".into(), "lap".into()],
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

#[derive(Debug, Clone, Copy, PartialEq)]
enum Scale {
    Scalar,
    Element(usize),
    Every,
    LastColumn,
}

#[derive(Debug, Clone)]
struct Param {
    file: String,
    path: String,
    scale: Scale,
    kind: Kind,
    value: String,
    offset: Option<ZeroStep>,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
struct ZeroStep {
    name: String,
    step: f64,
    #[serde(default)]
    plus_only: bool,
    why: String,
}

impl ZeroStep {
    fn matches(&self, name: &str) -> bool {
        let short = short_name(name);
        self.name == short || self.name == both_axles(&short)
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ZeroStepFile {
    step: Vec<ZeroStep>,
}

fn parse_zero_steps(text: &str) -> Result<Vec<ZeroStep>, String> {
    let file: ZeroStepFile = toml::from_str(text).map_err(|e| e.to_string())?;
    if let Some(s) = file.step.iter().find(|s| !(s.step.is_finite() && s.step > 0.0)) {
        return Err(format!("{}: step {} must be a positive number", s.name, s.step));
    }
    Ok(file.step)
}

fn load_zero_steps(data: &Path, id: &str) -> Result<Vec<ZeroStep>, String> {
    let path = data.join(zero_steps_path(id));
    if !path.exists() {
        println!("xtask sensitivity: no {}: every zero-valued parameter is skipped", path.display());
        return Ok(Vec::new());
    }
    let text = fs::read_to_string(&path).map_err(|e| format!("reading {}: {e}", path.display()))?;
    parse_zero_steps(&text).map_err(|e| format!("{}: {e}", path.display()))
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Change {
    Factor(f64),
    Add(f64),
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Side {
    Base,
    Minus,
    Plus,
}

impl Side {
    fn change(self, p: &Param, step: f64) -> Change {
        let sign = if self == Self::Minus { -1.0 } else { 1.0 };
        match (&p.offset, self) {
            (_, Self::Base) => Change::Factor(1.0),
            (Some(z), _) => Change::Add(sign * z.step),
            (None, _) => Change::Factor(1.0 + sign * step),
        }
    }

    fn tag(self) -> &'static str {
        match self {
            Self::Base => "",
            Self::Minus => "-",
            Self::Plus => "+",
        }
    }
}

#[derive(Debug, Default)]
struct Sorted {
    params: Vec<Param>,
    skipped: Vec<Skipped>,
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

    fn short(&self) -> String {
        short_name(&self.name())
    }
}

fn short_name(name: &str) -> String {
    name.split_once(':').map_or_else(|| name.to_string(), |(f, p)| format!("{}:{p}", short_file(f)))
}

fn both_axles(short: &str) -> String {
    short.split_once(':').map_or_else(
        || short.to_string(),
        |(f, p)| format!("{}:{p}", f.strip_suffix(".f").or_else(|| f.strip_suffix(".r")).unwrap_or(f)),
    )
}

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

#[derive(Debug, Clone)]
struct Skipped {
    name: String,
    kind: Kind,
    value: String,
    why: &'static str,
}

fn classify(file: &str, path: &str, kind: Kind, v: &toml::Value, steps: &[ZeroStep], out: &mut Sorted) {
    let base = format!("{file}:{path}");
    let param = |scale, value: String, offset| Param { file: file.into(), path: path.into(), scale, kind, value, offset };
    let skip = |name: String, value: String, why| Skipped { name, kind, value, why };
    let zero = |name: String, scale, value: String| match steps.iter().find(|s| s.matches(&name)) {
        Some(s) => Ok(param(scale, value, Some(s.clone()))),
        None => Err(skip(name, value, ZERO_UNSTEPPED)),
    };
    let float = |v: &toml::Value| v.as_float().filter(|x| *x != 0.0);
    let found: Vec<Result<Param, Skipped>> = match v {
        toml::Value::Float(0.0) => vec![zero(base, Scale::Scalar, v.to_string())],
        toml::Value::Float(_) => vec![Ok(param(Scale::Scalar, v.to_string(), None))],
        toml::Value::Integer(_) => vec![Err(skip(base, v.to_string(), "integer"))],
        toml::Value::Boolean(_) => vec![Err(skip(base, v.to_string(), "boolean"))],
        toml::Value::Array(a) if a.iter().any(toml::Value::is_table) => vec![Err(skip(base, "[...]".into(), "array of tables"))],
        toml::Value::Array(a) if !a.is_empty() && a.iter().all(|r| r.as_array().is_some_and(|r| r.last().is_some_and(|x| float(x).is_some()))) => {
            vec![Ok(param(Scale::LastColumn, format!("{} rows", a.len()), None))]
        }
        toml::Value::Array(a) if a.len() <= 4 && a.iter().all(|x| x.is_float() || x.is_integer()) => a
            .iter()
            .enumerate()
            .map(|(i, x)| match x {
                toml::Value::Float(f) if *f != 0.0 => Ok(param(Scale::Element(i), x.to_string(), None)),
                toml::Value::Float(_) => zero(format!("{base}[{i}]"), Scale::Element(i), x.to_string()),
                _ => Err(skip(format!("{base}[{i}]"), x.to_string(), "integer")),
            })
            .collect(),
        toml::Value::Array(a) if a.iter().any(|x| float(x).is_some()) && a.iter().all(|x| x.is_float() || x.is_integer()) => {
            vec![Ok(param(Scale::Every, format!("{} values", a.len()), None))]
        }
        _ => vec![Err(skip(base, compact(v), "no non-zero float to scale"))],
    };
    for f in found {
        match f {
            Ok(p) => out.params.push(p),
            Err(k) => out.skipped.push(k),
        }
    }
}

fn compact(v: &toml::Value) -> String {
    let s = v.to_string();
    if s.len() > 40 { format!("{}...", &s[..s.floor_char_boundary(37)]) } else { s }
}

fn scale(table: &mut toml::Table, p: &Param, change: Change) -> Result<(), String> {
    let mut keys = p.path.split('.');
    let first = keys.next().unwrap_or_default();
    let mut v = table.get_mut(first).ok_or_else(|| format!("{}: no {first}", p.name()))?;
    for k in keys {
        v = v.get_mut(k).ok_or_else(|| format!("{}: no {k}", p.name()))?;
    }
    let mul = |x: &mut toml::Value| {
        if let toml::Value::Float(f) = x {
            match change {
                Change::Factor(k) => *f *= k,
                Change::Add(d) => *f += d,
            }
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

struct Files {
    car: String,
    texts: BTreeMap<String, String>,
    copies: BTreeMap<String, String>,
    track: String,
    work: PathBuf,
}

impl Files {
    fn load(data: &Path, prov: &Provenance) -> Result<Self, String> {
        let mut texts = BTreeMap::new();
        for f in &prov.files {
            let p = data.join(f);
            texts.insert(f.clone(), fs::read_to_string(&p).map_err(|e| format!("reading {}: {e}", p.display()))?);
        }
        let targets = apex_vehicle::validation::TargetFile::path_for(&prov.car);
        let copies = fs::read_to_string(data.join(&targets)).ok().map(|t| (targets, t)).into_iter().collect();
        Ok(Self { car: prov.car.clone(), texts, copies, track: car::DEFAULT_TRACK.into(), work: root().join(OUT).join("work") })
    }

    fn write(&self, dir: &Path, change: Option<(&Param, Change)>) -> Result<(), String> {
        let data = dir.join("data");
        for (file, text) in &self.copies {
            let out = data.join(file);
            if let Some(parent) = out.parent() {
                fs::create_dir_all(parent).map_err(|e| format!("creating {}: {e}", parent.display()))?;
            }
            fs::write(&out, text).map_err(|e| format!("writing {}: {e}", out.display()))?;
        }
        for (file, text) in &self.texts {
            let mut table: toml::Table = text.parse().map_err(|e| format!("{file}: {e}"))?;
            if let Some((p, c)) = change
                && &p.file == file
            {
                scale(&mut table, p, c)?;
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

#[derive(Debug, Clone, Copy)]
struct Job {
    param: Option<usize>,
    side: Side,
}

impl Job {
    fn id(&self) -> String {
        self.param.map_or_else(|| "base".to_string(), |i| format!("{i:04}{}", self.side.tag()))
    }
}

fn jobs_for(params: &[Param]) -> Vec<Job> {
    let mut jobs = vec![Job { param: None, side: Side::Base }];
    for (i, p) in params.iter().enumerate() {
        if !p.offset.as_ref().is_some_and(|z| z.plus_only) {
            jobs.push(Job { param: Some(i), side: Side::Minus });
        }
        jobs.push(Job { param: Some(i), side: Side::Plus });
    }
    jobs
}

#[derive(Debug, Default)]
struct RunResult {
    metrics: BTreeMap<String, f64>,
    failures: Vec<String>,
    seconds: f64,
}

fn run_job(job: Job, step: f64, files: &Files, params: &[Param], exes: &Exes, cases: &[String]) -> RunResult {
    let id = job.id();
    let t = Instant::now();
    let mut r = RunResult::default();
    let dir = files.work.join(&id);
    let _ = fs::remove_dir_all(&dir);
    if let Err(e) = files.write(&dir, job.param.map(|i| (&params[i], job.side.change(&params[i], step)))) {
        r.failures.push(format!("files: {e}"));
        return r;
    }
    for case in cases {
        let summary = dir.join(format!("{case}.json"));
        let log = dir.join(format!("{case}.log"));
        let mut cmd = match case.as_str() {
            "chassis" => {
                let mut c = Command::new(exes.chassis.as_deref().unwrap_or(Path::new("chassis-rig")));
                c.current_dir(&dir).arg(&files.car).arg(dir.join("chassis-out")).arg("--validation-only").arg("--summary").arg(&summary);
                c
            }
            _ => {
                let mut c = Command::new(exes.drive.as_deref().unwrap_or(Path::new("drive")));
                let (laps, air, road) = (envelope::LAPS.to_string(), envelope::AIR_C.to_string(), envelope::ROAD_C.to_string());
                c.current_dir(root())
                    .args(["lap", &laps, "--car"])
                    .arg(dir.join("data").join(&files.car))
                    .args(["--track", &files.track, "--ambient", &air, "--track-temp", &road, "--record"])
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

fn last_line(log: &Path) -> String {
    let text = fs::read_to_string(log).unwrap_or_default();
    let line = text.lines().rev().map(str::trim).find(|l| !l.is_empty()).unwrap_or("exited non-zero");
    let line = line.rsplit_once(".toml: ").map_or(line, |(_, rest)| rest);
    line.strip_prefix("drive: ").unwrap_or(line).to_string()
}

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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Response {
    Noise,
    Monotone,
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

fn per_step(base: f64, minus: Option<f64>, plus: Option<f64>) -> Option<f64> {
    let d = match (minus, plus) {
        (Some(m), Some(p)) => (p - m) / 2.0,
        (None, Some(p)) => p - base,
        (Some(m), None) => base - m,
        (None, None) => return None,
    };
    d.is_finite().then_some(d)
}

fn zero_response(minus: Option<f64>, plus: Option<f64>, noise: f64, plus_only: bool) -> Option<Response> {
    if !plus_only {
        return response(minus, plus, noise);
    }
    plus.map(|p| if p.abs() < noise { Response::Noise } else { Response::Monotone })
}

#[derive(Debug)]
struct Swept {
    param: Param,
    minus: RunResult,
    plus: RunResult,
    elasticities: BTreeMap<String, f64>,
    per_step: BTreeMap<String, f64>,
    lap_response: Option<Response>,
}

impl Swept {
    fn lap_raw(&self) -> Option<f64> {
        self.elasticities.get(LAP_TIME).copied()
    }

    fn lap(&self) -> Option<f64> {
        self.lap_raw().filter(|_| self.lap_response == Some(Response::Monotone))
    }

    fn target(&self) -> Option<(&str, f64)> {
        self.elasticities
            .iter()
            .filter(|(k, _)| k.starts_with(TARGET_PREFIX))
            .map(|(k, e)| (k.as_str(), *e))
            .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
    }

    fn score(&self) -> f64 {
        self.lap().map_or(0.0, f64::abs).max(self.target().map_or(0.0, |t| t.1.abs()))
    }

    fn lap_per_step(&self) -> Option<f64> {
        self.per_step.get(LAP_TIME).copied().filter(|_| self.lap_response == Some(Response::Monotone))
    }

    fn target_change(&self, base: &RunResult) -> Option<(&str, f64, f64)> {
        self.per_step
            .iter()
            .filter(|(k, _)| k.starts_with(TARGET_PREFIX))
            .filter_map(|(k, d)| base.metrics.get(k).filter(|b| **b != 0.0).map(|b| (k.as_str(), *d, d / b.abs())))
            .max_by(|a, b| a.2.abs().total_cmp(&b.2.abs()))
    }
}

pub(crate) fn main(args: &[String]) -> ExitCode {
    if args.iter().any(|a| a == "--help" || a == "-h") {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    let mut o = match Options::parse(args) {
        Ok(o) => o,
        Err(e) => {
            eprintln!("xtask sensitivity: {e}");
            return ExitCode::from(2);
        }
    };
    o.spec = match CarSpec::resolve(&root(), &o.spec.id) {
        Ok(s) => s,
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
    let car = &o.spec.car;
    let out = root.join(OUT).join(&o.spec.id);
    fs::create_dir_all(&out).map_err(|e| format!("creating {}: {e}", out.display()))?;
    let work = out.join("work");
    let _ = fs::remove_dir_all(&work);

    let prov = Provenance::for_car(&data, car).ok_or_else(|| format!("{car} has no provenance file (data/{})", provenance::path_for(car)))??;
    let files = Files { track: o.spec.track.clone(), work: work.clone(), ..Files::load(&data, &prov)? };
    let audit = provenance::audit(&data, prov)?;
    let steps = load_zero_steps(&data, &o.spec.id)?;
    let mut sorted = Sorted::default();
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
        classify(&r.leaf.file, &r.leaf.path, kind, v, &steps, &mut sorted);
    }
    let Sorted { params, skipped } = sorted;
    let jobs = jobs_for(&params);
    let zeros = params.iter().filter(|p| p.offset.is_some()).count();
    println!(
        "xtask sensitivity: {}: {} parameters to sweep at -/+{}% and {zeros} zeros by their own step ({} runs of {}), {} skipped, {} filtered out",
        o.spec.title(),
        params.len() - zeros,
        o.step * 100.0,
        jobs.len(),
        o.cases.join(" + "),
        skipped.len(),
        by_kind
    );
    let log = out.join("build.log").to_string_lossy().to_string();
    let exes = build(&o.cases, &log)?;

    let next = AtomicUsize::new(0);
    let done = AtomicUsize::new(0);
    let results: Mutex<Vec<Option<RunResult>>> = Mutex::new((0..jobs.len()).map(|_| None).collect());
    std::thread::scope(|s| {
        for _ in 0..o.jobs.min(jobs.len()) {
            s.spawn(|| {
                loop {
                    let k = next.fetch_add(1, Ordering::Relaxed);
                    let Some(job) = jobs.get(k) else { break };
                    let r = run_job(*job, o.step, &files, &params, &exes, &o.cases);
                    let n = done.fetch_add(1, Ordering::Relaxed) + 1;
                    let what = job.param.map_or_else(
                        || "base".to_string(),
                        |i| match job.side.change(&params[i], o.step) {
                            Change::Factor(k) => format!("{} x{k}", params[i].name()),
                            Change::Add(d) => format!("{} {d:+}", params[i].name()),
                        },
                    );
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
    let results = results.into_iter();
    if !base.failures.is_empty() {
        eprintln!("xtask sensitivity: the unperturbed run failed: {}", base.failures.join("; "));
        return Ok(ExitCode::FAILURE);
    }

    let mut sides: Vec<[RunResult; 2]> = params.iter().map(|_| Default::default()).collect();
    for (job, r) in jobs.iter().zip(results).skip(1) {
        if let Some(i) = job.param {
            sides[i][usize::from(job.side == Side::Plus)] = r;
        }
    }
    let mut swept = Vec::new();
    let mut zero_swept = Vec::new();
    for (param, [minus, plus]) in params.into_iter().zip(sides) {
        let at = |r: &RunResult, k: &str| r.metrics.get(k).copied();
        let lap_delta = |r: &RunResult| base.metrics.get(LAP_TIME).and_then(|b| at(r, LAP_TIME).map(|t| t - b));
        if let Some(z) = &param.offset {
            let per_step = base.metrics.iter().filter_map(|(k, b)| per_step(*b, at(&minus, k), at(&plus, k)).map(|d| (k.clone(), d))).collect();
            let lap_response = base.metrics.get(LAP_TIME).and_then(|_| zero_response(lap_delta(&minus), lap_delta(&plus), o.lap_noise, z.plus_only));
            zero_swept.push(Swept { param, minus, plus, elasticities: BTreeMap::new(), per_step, lap_response });
            continue;
        }
        let elasticities = base.metrics.iter().filter_map(|(k, b)| elasticity(*b, at(&minus, k), at(&plus, k), o.step).map(|e| (k.clone(), e))).collect();
        let lap_response = base.metrics.get(LAP_TIME).and_then(|_| response(lap_delta(&minus), lap_delta(&plus), o.lap_noise));
        swept.push(Swept { param, minus, plus, elasticities, per_step: BTreeMap::new(), lap_response });
    }

    let md = markdown(o, &base, &swept, &zero_swept, &skipped, t0.elapsed().as_secs_f64());
    let json = report_json(o, &base, &swept, &zero_swept, &skipped);
    let (md_path, json_path) = (out.join("sensitivity.md"), out.join("sensitivity.json"));
    fs::write(&md_path, &md).map_err(|e| format!("writing {}: {e}", md_path.display()))?;
    fs::write(&json_path, serde_json::to_string_pretty(&json).unwrap_or_default()).map_err(|e| format!("writing {}: {e}", json_path.display()))?;
    let failed = swept.iter().chain(&zero_swept).filter(|s| !s.minus.failures.is_empty() || !s.plus.failures.is_empty()).count();
    println!(
        "xtask sensitivity: {} parameters and {} zeros in {:.0} s, {failed} with a failed run",
        swept.len(),
        zero_swept.len(),
        t0.elapsed().as_secs_f64()
    );
    println!("  {}\n  {}", md_path.display(), json_path.display());
    Ok(ExitCode::SUCCESS)
}

fn fmt_e(e: Option<f64>) -> String {
    e.map_or_else(|| "-".into(), |e| format!("{e:+.3}"))
}

fn markdown(o: &Options, base: &RunResult, swept: &[Swept], zeros: &[Swept], skipped: &[Skipped], seconds: f64) -> String {
    let mut s = String::new();
    let kinds: Vec<_> = o.kinds.iter().map(|k| k.label()).collect();
    let _ = writeln!(s, "# {} parameter sensitivity (APE-436)\n", o.spec.title());
    let _ = writeln!(
        s,
        "{} parameters ({}) scaled by -/+{}% one at a time; cases: {}{}. Elasticity: the metric's relative change over the parameter's \
         (1 = a 10 % change moves the metric 10 %). {} zeros moved by a step of their own (below), {} leaves skipped. {:.0} s.\n",
        swept.len(),
        kinds.join(", "),
        o.step * 100.0,
        o.cases.join(", "),
        if o.only.is_empty() { String::new() } else { format!("; only {}", o.only.join(", ")) },
        zeros.len(),
        skipped.len(),
        seconds
    );
    let mut counts: BTreeMap<Kind, usize> = BTreeMap::new();
    for p in swept {
        *counts.entry(p.param.kind).or_default() += 1;
    }
    let _ = writeln!(s, "Files: `car` {}, `tire.f`/`tire.r` and `wheel.f`/`wheel.r` the front and rear tire and wheel files it names.\n", o.spec.car);
    let _ = writeln!(s, "Swept by kind: {}.\n", counts.iter().map(|(k, n)| format!("{} {n}", k.label())).collect::<Vec<_>>().join(", "));
    let failed: Vec<_> = swept.iter().chain(zeros).filter(|p| !p.minus.failures.is_empty() || !p.plus.failures.is_empty()).collect();
    if !failed.is_empty() {
        let _ = writeln!(s, "**{} parameters with a failed run** (elasticity one-sided or missing):\n", failed.len());
        for p in &failed {
            let _ = writeln!(s, "- `{}`: {}", p.param.name(), p.minus.failures.iter().chain(&p.plus.failures).cloned().collect::<Vec<_>>().join("; "));
        }
        let _ = writeln!(s);
    }

    let row = |p: &Swept, cells: String| format!("| `{}` | {} | {} | {cells} |", p.param.short(), p.param.kind.label(), p.param.value);
    if let Some(lap) = base.metrics.get(LAP_TIME).filter(|_| !swept.is_empty()) {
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
            o.spec.track,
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

    s.push_str(&zero_markdown(o, base, zeros));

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

fn zero_markdown(o: &Options, base: &RunResult, zeros: &[Swept]) -> String {
    let mut s = String::new();
    if zeros.is_empty() {
        return s;
    }
    let _ = writeln!(
        s,
        "## Zero-valued parameters (APE-437)\n\nSet to zero, so a relative step can't move them: each is moved by the absolute step in \
         `data/{}` (both ways, or + only where it can't go below zero), and its effect is given per step in the metric's \
         own units (central difference, or one-sided for + only). Not comparable with the elasticities above.\n",
        zero_steps_path(&o.spec.id)
    );
    let step = |p: &Swept| p.param.offset.as_ref().map_or_else(String::new, |z| if z.plus_only { format!("+{}", z.step) } else { format!("±{}", z.step) });
    let lap_at = |r: &RunResult| match (base.metrics.get(LAP_TIME), r.metrics.get(LAP_TIME)) {
        (Some(b), Some(t)) => format!("{:+.3}", t - b),
        _ => "-".into(),
    };
    if base.metrics.contains_key(LAP_TIME) {
        let mut v: Vec<_> = zeros.iter().filter(|p| p.lap_per_step().is_some()).collect();
        v.sort_by(|a, b| b.lap_per_step().map_or(0.0, f64::abs).total_cmp(&a.lap_per_step().map_or(0.0, f64::abs)));
        let noise = zeros.iter().filter(|p| p.lap_response == Some(Response::Noise)).count();
        let odd: Vec<_> = zeros.iter().filter(|p| p.lap_response == Some(Response::NotMonotone)).map(|p| format!("`{}`", p.param.short())).collect();
        let _ = writeln!(
            s,
            "### By lap time\n\n{} of {} move the lap past the {:.3} s noise floor (monotone, or + only); {noise} within it{}.\n",
            v.len(),
            zeros.len(),
            o.lap_noise,
            if odd.is_empty() { String::new() } else { format!("; not monotone: {}", odd.join(", ")) }
        );
        if !v.is_empty() {
            let _ = writeln!(s, "| # | Parameter | Kind | Step | Lap time per step (s) | Lap time at - / + (s) |\n|---|---|---|---|---|---|");
            for (i, p) in v.iter().take(o.top).enumerate() {
                let minus = if p.param.offset.as_ref().is_some_and(|z| z.plus_only) { "-".into() } else { lap_at(&p.minus) };
                let _ = writeln!(
                    s,
                    "| {} | `{}` | {} | {} | {:+.3} | {minus} / {} |",
                    i + 1,
                    p.param.short(),
                    p.param.kind.label(),
                    step(p),
                    p.lap_per_step().unwrap_or(0.0),
                    lap_at(&p.plus)
                );
            }
            let _ = writeln!(s);
        }
    }
    let mut v: Vec<_> = zeros.iter().filter_map(|p| p.target_change(base).filter(|t| t.1 != 0.0).map(|t| (p, t))).collect();
    v.sort_by(|a, b| (b.1).2.abs().total_cmp(&(a.1).2.abs()));
    if !v.is_empty() {
        let _ = writeln!(
            s,
            "### By the validation targets\n\nEach parameter's largest change of a chassis-rig validation metric per step, in the \
             metric's units and as a share of its base value.\n"
        );
        let _ = writeln!(s, "| # | Parameter | Kind | Step | Of | Base | Change per step | Share |\n|---|---|---|---|---|---|---|---|");
        for (i, (p, (m, d, rel))) in v.iter().enumerate().take(o.top) {
            let _ = writeln!(
                s,
                "| {} | `{}` | {} | {} | {} | {} | {:+} | {:+.2}% |",
                i + 1,
                p.param.short(),
                p.param.kind.label(),
                step(p),
                m.trim_start_matches(TARGET_PREFIX),
                round(base.metrics[*m], 4),
                round(*d, 6),
                rel * 100.0
            );
        }
        let _ = writeln!(s);
    }
    let still: Vec<_> = zeros.iter().filter(|p| p.target_change(base).is_none_or(|t| t.1 == 0.0) && p.lap_per_step().is_none()).map(|p| format!("`{}`", p.param.short())).collect();
    if !still.is_empty() {
        let _ = writeln!(s, "No measured response: {}.
", still.join(", "));
    }
    s
}

fn report_json(o: &Options, base: &RunResult, swept: &[Swept], zeros: &[Swept], skipped: &[Skipped]) -> Value {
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
        "issue": "APE-436, APE-437",
        "lap_pace": "grip: 0.832 of the car's ramp-steer limit (APE-438)",
        "car": o.spec.car,
        "step": o.step,
        "cases": o.cases,
        "kinds": o.kinds.iter().map(|k| k.label()).collect::<Vec<_>>(),
        "only": o.only,
        "lap_noise_s": o.lap_noise,
        "base": base.metrics,
        "parameters": params,
        "zero_steps_file": format!("data/{}", zero_steps_path(&o.spec.id)),
        "zero_steps": zeros
            .iter()
            .map(|p| {
                let z = p.param.offset.as_ref();
                json!({
                    "name": p.param.name(),
                    "kind": p.param.kind.label(),
                    "step": z.map(|z| z.step),
                    "plus_only": z.is_some_and(|z| z.plus_only),
                    "why": z.map(|z| z.why.as_str()),
                    "lap_per_step_s": p.per_step.get(LAP_TIME),
                    "lap_response": p.lap_response.map(Response::label),
                    "target": p.target_change(base).map(|(m, d, r)| json!({ "metric": m, "per_step": d, "share": r })),
                    "failures": p.minus.failures.iter().chain(&p.plus.failures).collect::<Vec<_>>(),
                    "per_step": p.per_step,
                })
            })
            .collect::<Vec<_>>(),
        "skipped": skipped.iter().map(|k| json!({ "name": k.name, "kind": k.kind.label(), "value": k.value, "why": k.why })).collect::<Vec<_>>(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sweep_with(text: &str, steps: &[ZeroStep]) -> (Vec<Param>, Vec<Skipped>) {
        let table: toml::Table = text.parse().unwrap();
        let mut sorted = Sorted::default();
        for leaf in provenance::leaves("f.toml", text).unwrap() {
            let mut v = &toml::Value::Table(table.clone());
            for k in leaf.path.split('.') {
                v = v.get(k).unwrap();
            }
            classify("f.toml", &leaf.path, Kind::Est, v, steps, &mut sorted);
        }
        (sorted.params, sorted.skipped)
    }

    fn sweep(text: &str) -> (Vec<Param>, Vec<Skipped>) {
        sweep_with(text, &[])
    }

    fn step(name: &str, step: f64, plus_only: bool) -> ZeroStep {
        ZeroStep { name: name.into(), step, plus_only, why: String::new() }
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
                ("f.toml:a.v[1]", ZERO_UNSTEPPED),
                ("f.toml:a.v[2]", "integer"),
                ("f.toml:flag", "boolean"),
                ("f.toml:n", "integer"),
                ("f.toml:zero", ZERO_UNSTEPPED)
            ]
        );
    }

    #[test]
    fn scales_only_the_swept_part() {
        let (params, _) = sweep(TEXT);
        let mut t: toml::Table = TEXT.parse().unwrap();
        for p in &params {
            scale(&mut t, p, Change::Factor(1.1)).unwrap();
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
    fn a_zero_with_a_step_is_swept_by_adding_it() {
        let steps = [step("f.toml:zero", 0.5, false), step("f.toml:a.v[1]", 2.0, true)];
        let (params, skipped) = sweep_with(TEXT, &steps);
        let zeros: Vec<_> = params.iter().filter_map(|p| p.offset.as_ref().map(|z| (p.name(), z.step))).collect();
        assert_eq!(zeros, [("f.toml:a.v[1]".to_string(), 2.0), ("f.toml:zero".to_string(), 0.5)]);
        assert!(skipped.iter().all(|k| k.why != ZERO_UNSTEPPED), "{skipped:?}");
        let mut t: toml::Table = TEXT.parse().unwrap();
        let p = params.iter().find(|p| p.name() == "f.toml:zero").unwrap();
        scale(&mut t, p, Side::Minus.change(p, 0.1)).unwrap();
        assert_eq!(t["zero"].as_float(), Some(-0.5));
        let v1 = params.iter().find(|p| p.name() == "f.toml:a.v[1]").unwrap();
        scale(&mut t, v1, Side::Plus.change(v1, 0.1)).unwrap();
        assert_eq!(t["a"]["v"][1].as_float(), Some(2.0));
        assert_eq!(t["a"]["v"][0].as_float(), Some(1.0));
        let mass = params.iter().find(|p| p.name() == "f.toml:mass").unwrap();
        assert_eq!(Side::Minus.change(mass, 0.1), Change::Factor(0.9));
        assert_eq!(Side::Base.change(p, 0.1), Change::Factor(1.0));
    }

    #[test]
    fn a_plus_only_step_runs_one_side() {
        let steps = [step("f.toml:zero", 0.5, false), step("f.toml:a.v[1]", 2.0, true)];
        let (params, _) = sweep_with(TEXT, &steps);
        let ids: Vec<_> = jobs_for(&params).iter().map(Job::id).collect();
        let n = params.len();
        assert_eq!(ids.len(), 1 + 2 * n - 1);
        let v1 = params.iter().position(|p| p.name() == "f.toml:a.v[1]").unwrap();
        assert!(!ids.contains(&format!("{v1:04}-")) && ids.contains(&format!("{v1:04}+")), "{ids:?}");
    }

    #[test]
    fn steps_name_a_parameter_on_one_axle_or_both() {
        let tire = "tires/ff1600_front_placeholder.toml:lateral.phy1";
        assert!(step("tire:lateral.phy1", 0.003, false).matches(tire));
        assert!(step("tire.f:lateral.phy1", 0.003, false).matches(tire));
        assert!(!step("tire.r:lateral.phy1", 0.003, false).matches(tire));
        assert!(!step("tire:lateral.phy2", 0.003, false).matches(tire));
        assert!(step("car:front.bump_steer_deg_per_m", 2.0, false).matches("cars/ff1600_placeholder.toml:front.bump_steer_deg_per_m"));
        assert!(parse_zero_steps("[[step]]
name = \"car:x\"
step = 0.0
why = \"\"
").is_err());
        assert!(parse_zero_steps("[[step]]
name = \"car:x\"
step = 1.0
why = \"\"
sign = 1
").is_err());
    }

    #[test]
    fn every_zero_step_names_a_zero_parameter_of_the_ff1600() {
        let data = root().join("data");
        let steps = load_zero_steps(&data, car::DEFAULT_CAR).unwrap();
        let prov = Provenance::for_car(&data, car::UNNAMED_SPEC_CAR).unwrap().unwrap();
        let files = Files::load(&data, &prov).unwrap();
        let audit = provenance::audit(&data, prov).unwrap();
        let mut sorted = Sorted::default();
        for r in &audit.resolved {
            let table: toml::Table = files.texts[&r.leaf.file].parse().unwrap();
            let mut v = &toml::Value::Table(table);
            for k in r.leaf.path.split('.') {
                v = v.get(k).unwrap();
            }
            classify(&r.leaf.file, &r.leaf.path, audit.kind_of(r), v, &steps, &mut sorted);
        }
        for s in &steps {
            assert!(sorted.params.iter().any(|p| p.offset.as_ref() == Some(s)), "{} names no zero parameter", s.name);
        }
        let swept = sorted.params.iter().filter(|p| p.offset.is_some()).count();
        assert!(swept >= steps.len(), "{swept} zeros for {} steps", steps.len());
    }

    #[test]
    fn per_step_central_then_one_sided() {
        assert_eq!(per_step(10.0, Some(9.0), Some(12.0)), Some(1.5));
        assert_eq!(per_step(10.0, None, Some(12.0)), Some(2.0));
        assert_eq!(per_step(10.0, Some(9.0), None), Some(1.0));
        assert_eq!(per_step(10.0, None, None), None);
        assert_eq!(zero_response(None, Some(0.1), 0.05, true), Some(Response::Monotone));
        assert_eq!(zero_response(None, Some(0.01), 0.05, true), Some(Response::Noise));
        assert_eq!(zero_response(Some(-0.1), Some(0.1), 0.05, false), Some(Response::Monotone));
        assert_eq!(zero_response(None, Some(0.1), 0.05, false), None);
    }

    #[test]
    fn lap_responses_against_the_noise_floor() {
        let r = |m, p| response(Some(m), Some(p), 0.05).unwrap();
        assert_eq!(r(-0.03, 0.04), Response::Noise);
        assert_eq!(r(-0.2, 0.18), Response::Monotone);
        assert_eq!(r(-0.06, 0.0), Response::NotMonotone);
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
        let prov = Provenance::for_car(&data, car::UNNAMED_SPEC_CAR).unwrap().unwrap();
        let files = Files::load(&data, &prov).unwrap();
        files.write(&dir, None).unwrap();
        let car: toml::Table = fs::read_to_string(dir.join("data").join(car::UNNAMED_SPEC_CAR)).unwrap().parse().unwrap();
        let tire = car["front"]["tire"].as_str().unwrap();
        assert!(Path::new(tire).is_absolute() && tire.starts_with(&*dir.to_string_lossy().replace('\\', "/")), "{tire}");
        let mut copy = apex_vehicle::CarDefinition::load(&dir.join("data"), car::UNNAMED_SPEC_CAR).unwrap();
        let orig = apex_vehicle::CarDefinition::load(&data, car::UNNAMED_SPEC_CAR).unwrap();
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
