use super::car::{self, CarSpec};
use super::envelope::{self, Entry, Reference};
use super::{cargo, root, run_logged, read_log, tail};
use apex_vehicle::provenance::{self, Kind, Provenance};
use serde::Deserialize;
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::Path;
use std::process::{Command, ExitCode};

const OUT: &str = "out/validation";
const GRIP_LAP: &str = "lap_grip";

const USAGE: &str = "usage: cargo xtask validation [--car ID] [--envelope] [--reference] [--no-lap]

  A car's model-validation and uncertainty report (default the FF1600):
  every number its reference envelope measures, judged against its band,
  with the band's basis, confidence, tolerance and traced sources, and the
  behaviours the model has with no validated band (the gaps).
  Reads the car's last `cargo xtask envelope` run (out/envelope/<ID>/run-1)
  and runs one robot lap at the car's full grip (`drive lap 3 --pace
  grip:1`) for its lap-time band (data/targets/<ID>.toml).
  --car ID     the car (its file's name without _placeholder; default ff1600)
  --envelope   run `cargo xtask envelope --car ID` first
  --reference  report on the reference's numbers
               (data/reference/<ID>_v<N>.toml) instead of a run; no lap
  --no-lap     skip the grip lap (its band is listed, not judged)

Results: out/validation/<ID>/report.md and report.json. The behaviours,
and the sources of bands whose files cannot cite the registry, are in
data/validation/<ID>.toml. Exit 0 when nothing fails, 1 when a band
fails or a source does not resolve.";

fn trace_path(spec: &CarSpec) -> String {
    format!("data/validation/{}.toml", spec.id)
}

fn lap_targets_path(spec: &CarSpec) -> String {
    format!("data/targets/{}.toml", spec.id)
}

fn sensitivity_path(spec: &CarSpec) -> String {
    format!("out/sensitivity/{}/sensitivity.json", spec.id)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Status {
    Failing,
    Validated,
    Untraced,
    Plausible,
    Feel,
    Behaviour,
    Unbanded,
}

impl Status {
    const ALL: [Status; 7] = [Status::Failing, Status::Validated, Status::Untraced, Status::Plausible, Status::Feel, Status::Behaviour, Status::Unbanded];

    pub(crate) fn label(self) -> &'static str {
        match self {
            Status::Failing => "failing",
            Status::Validated => "validated",
            Status::Untraced => "weakly sourced",
            Status::Plausible => "plausible only",
            Status::Feel => "set for feel",
            Status::Behaviour => "behaviour check",
            Status::Unbanded => "unvalidated",
        }
    }

    fn means(self) -> &'static str {
        match self {
            Status::Failing => "outside its band, or not measured",
            Status::Validated => "inside a band from the regulations, a publication or a physics identity, its sources traced",
            Status::Untraced => "inside a band said to be published or regulated, but its sources are untraced or of low confidence",
            Status::Plausible => "inside a band we estimated: plausible for the class, NOT validated against a real car",
            Status::Feel => "inside a band set for how the car drives: a choice, not realism",
            Status::Behaviour => "a rule of the simulation (the scenario happened, upright, no wheel on the grass): not about realism",
            Status::Unbanded => "measured, no band: our own number, not checked against anything",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Standing {
    Failing,
    Validated,
    Partly,
    Weak,
    Plausible,
    Feel,
    Behaviour,
    Unvalidated,
}

impl Standing {
    const ALL: [Standing; 8] = [Standing::Failing, Standing::Validated, Standing::Partly, Standing::Weak, Standing::Plausible, Standing::Feel, Standing::Behaviour, Standing::Unvalidated];

    fn of(members: &[Status]) -> Standing {
        let has = |s: Status| members.contains(&s);
        let banded = members.iter().filter(|s| **s != Status::Unbanded).count();
        if has(Status::Failing) {
            Standing::Failing
        } else if banded > 0 && members.iter().all(|s| *s == Status::Validated) {
            Standing::Validated
        } else if has(Status::Validated) {
            Standing::Partly
        } else if has(Status::Untraced) {
            Standing::Weak
        } else if has(Status::Plausible) {
            Standing::Plausible
        } else if has(Status::Feel) {
            Standing::Feel
        } else if has(Status::Behaviour) {
            Standing::Behaviour
        } else {
            Standing::Unvalidated
        }
    }

    pub(crate) fn label(self) -> &'static str {
        match self {
            Standing::Failing => "failing",
            Standing::Validated => "validated",
            Standing::Partly => "partly validated",
            Standing::Weak => "weakly sourced",
            Standing::Plausible => "plausible only",
            Standing::Feel => "set for feel",
            Standing::Behaviour => "behaviour checks only",
            Standing::Unvalidated => "unvalidated",
        }
    }

    fn means(self) -> &'static str {
        match self {
            Standing::Failing => "a number of it is outside its band",
            Standing::Validated => "every number it has is inside a validated band",
            Standing::Partly => "some numbers validated; the rest only estimated or not banded at all",
            Standing::Weak => "its best band is published but weakly sourced",
            Standing::Plausible => "its bands are all our estimates",
            Standing::Feel => "its bands are set for feel",
            Standing::Behaviour => "only simulation rules check it",
            Standing::Unvalidated => "no band at all: a gap",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Confidence {
    High,
    Medium,
    Low,
    None,
}

impl Confidence {
    fn label(self) -> &'static str {
        match self {
            Confidence::High => "high",
            Confidence::Medium => "medium",
            Confidence::Low => "low",
            Confidence::None => "n/a",
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct TraceFile {
    pub(crate) car: String,
    #[serde(skip)]
    pub(crate) path: String,
    #[serde(default, rename = "trace")]
    pub(crate) traces: Vec<Trace>,
    #[serde(rename = "behaviour")]
    pub(crate) behaviours: Vec<Behaviour>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Trace {
    pub(crate) metrics: Vec<String>,
    pub(crate) refs: Vec<String>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Behaviour {
    pub(crate) name: String,
    pub(crate) about: String,
    #[serde(default)]
    pub(crate) metrics: Vec<String>,
    #[serde(default)]
    pub(crate) elsewhere: Option<String>,
    pub(crate) gap: String,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct LapTargets {
    #[serde(rename = "car")]
    _car: String,
    lap: Vec<LapBand>,
    #[serde(default, rename = "robot_lap")]
    _robot_lap: Vec<toml::Value>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct LapBand {
    track: String,
    lap_s: [f64; 2],
    basis: String,
    source: String,
}

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Resolved {
    pub(crate) id: String,
    pub(crate) title: Option<String>,
    pub(crate) url: Option<String>,
    pub(crate) kind: Option<String>,
}

#[derive(Debug, Clone)]
pub(crate) struct Judged {
    pub(crate) key: String,
    pub(crate) entry: Entry,
    pub(crate) status: Status,
    pub(crate) confidence: Confidence,
    pub(crate) margin: Option<f64>,
    pub(crate) refs: Vec<Resolved>,
    pub(crate) broken: Vec<String>,
}

#[derive(Debug)]
pub(crate) struct Report {
    pub(crate) title: String,
    pub(crate) trace: String,
    pub(crate) sensitivity: String,
    pub(crate) from: String,
    pub(crate) metrics: Vec<Judged>,
    pub(crate) behaviours: Vec<(Behaviour, Standing, Vec<usize>)>,
    pub(crate) orphans: Vec<usize>,
    pub(crate) problems: Vec<String>,
    params: BTreeMap<Kind, usize>,
    estimates: Vec<(String, f64)>,
}

pub(crate) fn main(args: &[String]) -> ExitCode {
    if args.iter().any(|a| a == "--help" || a == "-h") {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    let (id, args) = match car::parse_car(args) {
        Ok(x) => x,
        Err(e) => {
            eprintln!("xtask validation: {e}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    if let Some(bad) = args.iter().find(|a| !["--envelope", "--reference", "--no-lap"].contains(&a.as_str())) {
        eprintln!("xtask validation: unknown argument {bad}\n\n{USAGE}");
        return ExitCode::from(2);
    }
    let flag = |f: &str| args.iter().any(|a| a == f);
    let root = root();
    if let Err(e) = std::env::set_current_dir(&root) {
        eprintln!("xtask validation: cannot enter {}: {e}", root.display());
        return ExitCode::FAILURE;
    }
    let spec = match CarSpec::resolve(&root, &id) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("xtask validation: {e}");
            return ExitCode::from(2);
        }
    };
    let out = format!("{OUT}/{}", spec.id);
    let _ = fs::create_dir_all(&out);
    if flag("--envelope") {
        println!("validation: running `cargo xtask envelope --car {}` first", spec.id);
        let log = format!("{out}/envelope.log");
        let Ok(exe) = std::env::current_exe() else { return ExitCode::FAILURE };
        if !run_logged(Command::new(exe).args(["envelope", "--car", &spec.id]), &log) {
            println!("validation: the envelope did not pass (log: {log}); reporting on its numbers anyway");
        }
    }
    let envelope_run = format!("{}/run-1", envelope::out_dir(&spec.id));
    let (from, mut metrics) = if flag("--reference") {
        match reference_metrics(&root, &spec) {
            Ok(m) => (format!("the approved reference {} (working tree)", spec.reference), m),
            Err(e) => {
                eprintln!("xtask validation: {e}");
                return ExitCode::FAILURE;
            }
        }
    } else {
        match run_metrics(Path::new(&envelope_run)) {
            Ok(m) if !m.is_empty() => (format!("the last envelope run ({envelope_run})"), m),
            Ok(_) | Err(_) => {
                eprintln!("xtask validation: no envelope run in {envelope_run}: run `cargo xtask envelope --car {}` (or pass --envelope, or --reference)", spec.id);
                return ExitCode::FAILURE;
            }
        }
    };
    let lap = !flag("--reference") && !flag("--no-lap");
    match grip_lap(&root, &spec, &out, lap) {
        Ok(found) => metrics.extend(found),
        Err(e) => {
            eprintln!("xtask validation: {e}");
            return ExitCode::FAILURE;
        }
    }
    let report = match load_inputs(&root, &spec).and_then(|(trace, prov)| Ok(judge(&root, &from, metrics, &trace, &prov, params(&root.join("data"), &prov)?, estimates(&spec)))) {
        Ok(r) => Report { title: spec.title(), sensitivity: sensitivity_path(&spec), ..r },
        Err(e) => {
            eprintln!("xtask validation: {e}");
            return ExitCode::FAILURE;
        }
    };
    let md = markdown(&report);
    let _ = fs::write(format!("{out}/report.md"), &md);
    let _ = fs::write(format!("{out}/report.json"), serde_json::to_string_pretty(&to_json(&report)).unwrap_or_default());
    print!("{}", console(&report));
    println!("report: {out}/report.md, {out}/report.json");
    if report.metrics.iter().any(|m| m.status == Status::Failing) || !report.problems.is_empty() { ExitCode::FAILURE } else { ExitCode::SUCCESS }
}

fn reference_metrics(root: &Path, spec: &CarSpec) -> Result<BTreeMap<String, Entry>, String> {
    let text = fs::read_to_string(root.join(&spec.reference)).map_err(|e| format!("{}: {e}", spec.reference))?;
    let r: Reference = toml::from_str(&text.replace("\r\n", "\n")).map_err(|e| format!("{}: {e}", spec.reference))?;
    Ok(r.metrics)
}

fn run_metrics(dir: &Path) -> Result<BTreeMap<String, Entry>, String> {
    let mut m = BTreeMap::new();
    for case in envelope::CASES {
        let file = if case == "scenarios" { dir.join("scenario/result.json") } else { dir.join(format!("{case}.json")) };
        let Ok(text) = fs::read_to_string(&file) else { continue };
        let doc: Value = serde_json::from_str(&text).map_err(|e| format!("{}: {e}", file.display()))?;
        m.extend(envelope::flatten(case, &doc));
    }
    Ok(m)
}

fn grip_lap(root: &Path, spec: &CarSpec, out: &str, run: bool) -> Result<BTreeMap<String, Entry>, String> {
    let lap_targets = lap_targets_path(spec);
    let Ok(text) = fs::read_to_string(root.join(&lap_targets)) else {
        println!("validation: no {lap_targets}: {} has no lap-time band, no grip lap", spec.title());
        return Ok(BTreeMap::new());
    };
    let targets: LapTargets = toml::from_str(&text).map_err(|e| format!("{lap_targets}: {e}"))?;
    let Some(band) = targets.lap.iter().find(|b| b.track == spec.track) else {
        println!("validation: {lap_targets} has no [[lap]] band for {}, no grip lap", spec.track);
        return Ok(BTreeMap::new());
    };
    let mut value = None;
    if run {
        let summary = format!("{out}/{GRIP_LAP}.json");
        let log = format!("{out}/{GRIP_LAP}.log");
        let _ = fs::remove_file(&summary);
        let laps = envelope::LAPS.to_string();
        let (air, road) = (envelope::AIR_C.to_string(), envelope::ROAD_C.to_string());
        print!("validation: a robot lap at the car's full grip (drive lap {laps} --pace grip:1) ... ");
        let _ = std::io::Write::flush(&mut std::io::stdout());
        let mut cmd = cargo();
        cmd.args(["run", "--release", "-q", "-p", "apex-drive", "--", "lap", &laps, "--pace", "grip:1", "--car", &spec.car, "--track", &spec.track, "--ambient", &air, "--track-temp", &road, "--summary", &summary]);
        let ok = run_logged(&mut cmd, &log);
        let doc = fs::read_to_string(&summary).ok().and_then(|s| serde_json::from_str::<Value>(&s).ok());
        match (ok, doc) {
            (true, Some(d)) => {
                value = envelope::flatten("lap", &d).get("lap.best").and_then(|e| e.value);
                println!("{}", value.map_or("no valid lap".into(), |v| format!("best {v:.3} s")));
            }
            _ => return Err(format!("the grip lap failed (log: {log})\n{}", tail(&read_log(&log), 12))),
        }
    }
    let source = format!("{lap_targets}: {}", band.source);
    let entry = if run {
        Entry { value, unit: "s".into(), case: GRIP_LAP.into(), min: Some(band.lap_s[0]), max: Some(band.lap_s[1]), basis: Some(band.basis.clone()), source: Some(source) }
    } else {
        let not_run = format!("not run here (--reference or --no-lap): the {} band {} .. {} s is listed, not judged; {source}", band.basis, num(band.lap_s[0]), num(band.lap_s[1]));
        Entry { value: None, unit: "s".into(), case: GRIP_LAP.into(), min: None, max: None, basis: None, source: Some(not_run) }
    };
    Ok(BTreeMap::from([(format!("{GRIP_LAP}.best"), entry)]))
}

fn load_inputs(root: &Path, spec: &CarSpec) -> Result<(TraceFile, Provenance), String> {
    let data = root.join("data");
    let path = trace_path(spec);
    let trace = match fs::read_to_string(root.join(&path)) {
        Ok(text) => TraceFile { path: path.clone(), ..toml::from_str(&text).map_err(|e| format!("{path}: {e}"))? },
        Err(_) => {
            println!("validation: no {path}: {} has no behaviours or traces listed", spec.title());
            TraceFile { car: spec.car.clone(), path, traces: Vec::new(), behaviours: Vec::new() }
        }
    };
    if trace.car != spec.car {
        return Err(format!("{} is for {}, not {}", trace.path, trace.car, spec.car));
    }
    let prov = Provenance::for_car(&data, &trace.car).ok_or(format!("no provenance file for {}", trace.car))??;
    Ok((trace, prov))
}

fn params(data: &Path, prov: &Provenance) -> Result<BTreeMap<Kind, usize>, String> {
    Ok(provenance::audit(data, prov.clone())?.counts())
}

fn estimates(spec: &CarSpec) -> Vec<(String, f64)> {
    let Some(doc) = fs::read_to_string(sensitivity_path(spec)).ok().and_then(|s| serde_json::from_str::<Value>(&s).ok()) else { return Vec::new() };
    let mut v: Vec<(String, f64)> = doc["parameters"]
        .as_array()
        .into_iter()
        .flatten()
        .filter(|p| p["kind"] == "est")
        .filter_map(|p| {
            let lap = p["lap_elasticity"].as_f64().map(f64::abs);
            let target = p["target"]["elasticity"].as_f64().map(f64::abs);
            let worst = lap.into_iter().chain(target).fold(None, |a: Option<f64>, b| Some(a.map_or(b, |a| a.max(b))))?;
            Some((p["name"].as_str()?.to_string(), worst))
        })
        .collect();
    v.sort_by(|a, b| b.1.total_cmp(&a.1));
    v.truncate(10);
    v
}

pub(crate) fn matches(pattern: &str, key: &str) -> bool {
    match pattern.split_once('*') {
        None => pattern == key,
        Some((head, rest)) => key.starts_with(head) && (0..=key.len() - head.len()).any(|i| matches(rest, &key[head.len() + i..])),
    }
}

fn source_ids(text: &str) -> Vec<String> {
    let mut ids = Vec::new();
    let b = text.as_bytes();
    for (i, w) in b.windows(2).enumerate() {
        let before = i == 0 || !b[i - 1].is_ascii_alphanumeric();
        if before && w[0] == b'S' && w[1].is_ascii_digit() {
            let end = (i + 1..b.len()).find(|&j| !b[j].is_ascii_digit()).unwrap_or(b.len());
            if end == b.len() || !b[end].is_ascii_alphanumeric() {
                let id = text[i..end].to_string();
                if !ids.contains(&id) {
                    ids.push(id);
                }
            }
        }
    }
    ids
}

fn resolve(id: &str, prov: &Provenance, root: &Path) -> Option<Resolved> {
    if let Some(s) = prov.source(id) {
        return Some(Resolved { id: id.into(), title: Some(s.title.clone()), url: Some(s.url.clone()), kind: Some(s.kind.clone()) });
    }
    let (file, anchor) = id.split_once('#').unwrap_or((id, ""));
    let text = fs::read_to_string(root.join(file)).ok()?;
    let found = anchor.is_empty() || text.lines().filter(|l| l.starts_with('#')).any(|l| heading_anchor(l) == anchor);
    found.then(|| Resolved { id: id.into(), title: None, url: None, kind: Some("document".into()) })
}

fn heading_anchor(line: &str) -> String {
    let text = line.trim_start_matches('#').trim().to_lowercase();
    text.chars().filter_map(|c| if c.is_alphanumeric() || c == '-' || c == '_' { Some(c) } else if c == ' ' { Some('-') } else { None }).collect()
}

fn confidence(basis: &str, source: &str, refs: &[Resolved]) -> Confidence {
    let strong = |r: &Resolved| matches!(r.kind.as_deref(), Some("regulation" | "manufacturer" | "datasheet" | "standard"));
    if source.contains("low confidence") {
        return Confidence::Low;
    }
    match basis {
        "reg" | "measured" => Confidence::High,
        "pub" if refs.iter().any(strong) => Confidence::High,
        "pub" if !refs.is_empty() => Confidence::Medium,
        "pub" => Confidence::Low,
        "inf" => Confidence::Medium,
        "est" => Confidence::Low,
        _ => Confidence::None,
    }
}

fn margin(e: &Entry) -> Option<f64> {
    let v = e.value?;
    match (e.min, e.max) {
        (Some(lo), Some(hi)) if hi > lo => Some((v - lo).min(hi - v) / (hi - lo)),
        _ => None,
    }
}

fn status(e: &Entry, traced: bool, low: bool) -> Status {
    let banded = e.min.is_some() || e.max.is_some();
    if !banded {
        return Status::Unbanded;
    }
    let inside = e.value.is_some_and(|v| e.min.is_none_or(|lo| v >= lo) && e.max.is_none_or(|hi| v <= hi));
    if !inside {
        return Status::Failing;
    }
    match e.basis.as_deref().unwrap_or("") {
        "reg" | "pub" if traced && !low => Status::Validated,
        "reg" | "pub" => Status::Untraced,
        "inf" | "measured" => Status::Validated,
        "est" => Status::Plausible,
        "feel" => Status::Feel,
        _ => Status::Behaviour,
    }
}

pub(crate) fn judge(root: &Path, from: &str, metrics: BTreeMap<String, Entry>, trace: &TraceFile, prov: &Provenance, params: BTreeMap<Kind, usize>, estimates: Vec<(String, f64)>) -> Report {
    let tr = &trace.path;
    let mut problems = Vec::new();
    for t in &trace.traces {
        for p in &t.metrics {
            if !metrics.keys().any(|k| matches(p, k)) {
                problems.push(format!("{tr}: [[trace]] {p} matches no metric"));
            }
        }
    }
    let judged: Vec<Judged> = metrics
        .into_iter()
        .map(|(key, entry)| {
            let source = entry.source.clone().unwrap_or_default();
            let mut ids = source_ids(&source);
            for t in trace.traces.iter().filter(|t| t.metrics.iter().any(|p| matches(p, &key))) {
                ids.extend(t.refs.iter().filter(|r| !ids.contains(r)).cloned().collect::<Vec<_>>());
            }
            let (mut refs, mut broken) = (Vec::new(), Vec::new());
            for id in ids {
                match resolve(&id, prov, root) {
                    Some(r) => refs.push(r),
                    None => broken.push(id),
                }
            }
            let basis = entry.basis.clone().unwrap_or_default();
            let banded = entry.min.is_some() || entry.max.is_some();
            let confidence = if banded { confidence(&basis, &source, &refs) } else { Confidence::None };
            let status = status(&entry, !refs.is_empty(), confidence == Confidence::Low);
            Judged { margin: margin(&entry), key, entry, status, confidence, refs, broken }
        })
        .collect();
    for j in judged.iter().filter(|j| !j.broken.is_empty()) {
        problems.push(format!("{}: source {} does not resolve (not in the provenance registry, nor a file and heading)", j.key, j.broken.join(", ")));
    }
    let mut covered = vec![false; judged.len()];
    let behaviours = trace
        .behaviours
        .iter()
        .map(|b| {
            let members: Vec<usize> = (0..judged.len()).filter(|&i| b.metrics.iter().any(|p| matches(p, &judged[i].key))).collect();
            for p in &b.metrics {
                if !judged.iter().any(|j| matches(p, &j.key)) {
                    problems.push(format!("{tr}: behaviour {:?}: {p} matches no metric", b.name));
                }
            }
            for &i in &members {
                covered[i] = true;
            }
            let statuses: Vec<Status> = members.iter().map(|&i| judged[i].status).collect();
            (b.clone(), Standing::of(&statuses), members)
        })
        .collect();
    let orphans = (0..judged.len()).filter(|&i| !covered[i] && judged[i].status != Status::Unbanded).collect();
    Report { title: car::DEFAULT_CAR.to_uppercase(), trace: trace.path.clone(), sensitivity: String::new(), from: from.into(), metrics: judged, behaviours, orphans, problems, params, estimates }
}

fn band(e: &Entry) -> String {
    match (e.min, e.max) {
        (Some(lo), Some(hi)) => format!("{} .. {}", num(lo), num(hi)),
        (Some(lo), None) => format!(">= {}", num(lo)),
        (None, Some(hi)) => format!("<= {}", num(hi)),
        (None, None) => "-".into(),
    }
}

fn num(v: f64) -> String {
    let s = format!("{v:.4}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s.is_empty() || s == "-" { "0".into() } else { s.to_string() }
}

fn value(e: &Entry) -> String {
    e.value.map_or("not measured".into(), |v| format!("{} {}", num(v), e.unit).trim_end().to_string())
}

fn cell(s: &str) -> String {
    s.replace('|', "\\|").replace('\n', " ")
}

fn refs_cell(j: &Judged) -> String {
    let mut parts: Vec<String> = j
        .refs
        .iter()
        .map(|r| match (&r.title, &r.url) {
            (Some(t), Some(u)) => format!("[{}]({u} \"{}\")", r.id, cell(t).replace('"', "'")),
            _ => format!("`{}`", r.id),
        })
        .collect();
    parts.extend(j.broken.iter().map(|b| format!("**{b}: unresolved**")));
    if parts.is_empty() { "none".into() } else { parts.join(", ") }
}

fn counts(r: &Report) -> BTreeMap<Status, usize> {
    let mut c: BTreeMap<Status, usize> = Status::ALL.iter().map(|s| (*s, 0)).collect();
    for m in &r.metrics {
        *c.entry(m.status).or_default() += 1;
    }
    c
}

fn behaviour_counts(r: &Report) -> BTreeMap<Standing, usize> {
    let mut c: BTreeMap<Standing, usize> = Standing::ALL.iter().map(|s| (*s, 0)).collect();
    for (_, s, _) in &r.behaviours {
        *c.entry(*s).or_default() += 1;
    }
    c
}

fn tally(r: &Report, members: &[usize]) -> String {
    if members.is_empty() {
        return "none measured".into();
    }
    let parts: Vec<String> = Status::ALL
        .iter()
        .filter_map(|st| {
            let n = members.iter().filter(|&&i| r.metrics[i].status == *st).count();
            (n > 0).then(|| format!("{n} {}", st.label()))
        })
        .collect();
    parts.join(", ")
}

fn console(r: &Report) -> String {
    let mut s = String::new();
    let _ = writeln!(s, "validation of the {} from {}:", r.title, r.from);
    for (st, n) in counts(r) {
        let _ = writeln!(s, "  {:<22} {n:>4} metrics", st.label());
    }
    for (beh, st, members) in &r.behaviours {
        let _ = writeln!(s, "  {:<22} {} ({})", st.label(), beh.name, tally(r, members));
    }
    for j in r.metrics.iter().filter(|j| j.status == Status::Failing) {
        let _ = writeln!(s, "FAIL {}: {} (band {}, {})", j.key, value(&j.entry), band(&j.entry), j.entry.basis.as_deref().unwrap_or("?"));
    }
    for p in &r.problems {
        let _ = writeln!(s, "PROBLEM {p}");
    }
    s
}

fn banded_table(s: &mut String, r: &Report, rows: &[&Judged]) {
    let _ = writeln!(s, "| Metric | Value | Band | Basis | Confidence | Margin | Sources | Where the band comes from |\n|---|---|---|---|---|---|---|---|");
    for j in rows {
        let _ = writeln!(
            s,
            "| `{}` | {} | {} | {} | {} | {} | {} | {} |",
            j.key,
            value(&j.entry),
            band(&j.entry),
            j.entry.basis.as_deref().unwrap_or("?"),
            j.confidence.label(),
            j.margin.map_or("-".into(), |m| format!("{:.0} %", 100.0 * m)),
            refs_cell(j),
            cell(j.entry.source.as_deref().unwrap_or(""))
        );
    }
    let _ = r;
    s.push('\n');
}

pub(crate) fn markdown(r: &Report) -> String {
    let mut s = String::new();
    let _ = writeln!(s, "# {} model validation and uncertainty\n", r.title);
    let _ = writeln!(s, "From {}. `cargo xtask validation` (APE-338) writes this file; the behaviours and the sources of bands whose files cannot cite the registry are in `{}`.\n", r.from, r.trace);
    let _ = writeln!(s, "Every number the {}'s reference envelope measures (`cargo xtask envelope`: chassis-rig, its manoeuvre suite, tire-rig, ffb-replay, `drive lap 3`, its scenarios), and a robot lap at the car's full grip for its lap-time band, judged as:\n", r.title);
    let _ = writeln!(s, "| Metrics | Count | Meaning |\n|---|---|---|");
    for (st, n) in counts(r) {
        let _ = writeln!(s, "| {} | {n} | {} |", st.label(), st.means());
    }
    let _ = writeln!(s, "\n| Behaviours | Count | Meaning |\n|---|---|---|");
    for (st, n) in behaviour_counts(r) {
        let _ = writeln!(s, "| {} | {n} | {} |", st.label(), st.means());
    }
    let _ = writeln!(s, "\nConfidence: **high** for regulations and for published figures from a manufacturer, datasheet or standard; **medium** for figures from builders' or secondary listings and for physics identities (as good as their inputs); **low** for our estimates, for published bands with no traced source, and where the source says so; **n/a** for feel and behaviour checks. Margin: how far inside its band the value sits, as a share of the band's width from its nearer edge (0 % on the edge, 50 % in the middle).\n");

    let _ = writeln!(s, "## Behaviours\n\nWhat the model does, and what its numbers can claim. One validated number does not validate the rest of a behaviour: it is validated only when every number it has is.\n");
    let _ = writeln!(s, "| Behaviour | Status | Its metrics | What would close the gap |\n|---|---|---|---|");
    for (beh, st, members) in &r.behaviours {
        let elsewhere = beh.elsewhere.as_deref().map_or(String::new(), |e| format!(" Also checked: {}.", cell(e)));
        let _ = writeln!(s, "| **{}**: {} | {} | {} | {}.{elsewhere} |", cell(&beh.name), cell(&beh.about), st.label(), tally(r, members), cell(&beh.gap));
    }
    s.push('\n');

    let failing: Vec<&Judged> = r.metrics.iter().filter(|j| j.status == Status::Failing).collect();
    let _ = writeln!(s, "## Failing ({})\n", failing.len());
    if failing.is_empty() {
        let _ = writeln!(s, "None.\n");
    } else {
        banded_table(&mut s, r, &failing);
    }
    for (title, st, note) in [
        ("Validated", Status::Validated, "Inside bands from the regulations, a publication or a physics identity, with their sources traced."),
        ("Weakly sourced", Status::Untraced, "Said to be published or regulated, but citing nothing that resolves, or sources of low confidence: closer to an estimate than a validation."),
        ("Plausible only: not validated", Status::Plausible, "Inside bands we estimated for the class. They show the car is plausible, not that it is right: no real car of the class has been measured doing this."),
        ("Set for feel", Status::Feel, "Inside bands chosen for how the car drives."),
        ("Behaviour checks", Status::Behaviour, "Rules of the simulation and its scenarios, not claims about the real car."),
    ] {
        let rows: Vec<&Judged> = r.metrics.iter().filter(|j| j.status == st).collect();
        let _ = writeln!(s, "## {title} ({})\n\n{note}\n", rows.len());
        if !rows.is_empty() {
            banded_table(&mut s, r, &rows);
        }
    }
    if !r.orphans.is_empty() {
        let _ = writeln!(s, "## Banded metrics in no behaviour ({})\n", r.orphans.len());
        for &i in &r.orphans {
            let _ = writeln!(s, "- `{}`", r.metrics[i].key);
        }
        s.push('\n');
    }

    let unbanded: Vec<&Judged> = r.metrics.iter().filter(|j| j.status == Status::Unbanded).collect();
    let _ = writeln!(s, "## Unvalidated: measured, no band ({})\n\nThe envelope's baseline for these is our own number: it catches a change, not an error. By behaviour:\n", unbanded.len());
    let _ = writeln!(s, "| Behaviour | Unbanded metrics | Examples |\n|---|---|---|");
    let mut in_some = vec![false; r.metrics.len()];
    for (beh, _, members) in &r.behaviours {
        let un: Vec<&str> = members.iter().filter(|&&i| r.metrics[i].status == Status::Unbanded).map(|&i| r.metrics[i].key.as_str()).collect();
        for &i in members {
            in_some[i] = true;
        }
        if !un.is_empty() {
            let ex: Vec<String> = un.iter().take(3).map(|k| format!("`{k}`")).collect();
            let _ = writeln!(s, "| {} | {} | {}{} |", cell(&beh.name), un.len(), ex.join(", "), if un.len() > 3 { ", ..." } else { "" });
        }
    }
    let rest = (0..r.metrics.len()).filter(|&i| !in_some[i] && r.metrics[i].status == Status::Unbanded).count();
    if rest > 0 {
        let _ = writeln!(s, "| (in no behaviour: run counts, timings, positions) | {rest} | |");
    }
    let _ = writeln!(s, "\nThe full list is in `report.json`.\n");

    let total: usize = r.params.values().sum();
    let _ = writeln!(s, "## The parameters behind them\n\nWhere the car's {total} numeric parameters come from (`data/provenance/`, `chassis-rig` prints the sourced list):\n");
    let _ = writeln!(s, "| Kind | Parameters |\n|---|---|");
    for (k, n) in &r.params {
        let _ = writeln!(s, "| {} | {n} |", k.label());
    }
    if r.estimates.is_empty() {
        let _ = writeln!(s, "\n`cargo xtask sensitivity` ranks the estimates by how much they move the lap and the targets; with its `{}` present this report lists the ten to measure first.\n", r.sensitivity);
    } else {
        let _ = writeln!(s, "\nThe estimates that move the lap or a validation target most (`{}`, largest elasticity): measure these first.\n\n| Parameter | Largest elasticity |\n|---|---|", r.sensitivity);
        for (name, e) in &r.estimates {
            let _ = writeln!(s, "| `{name}` | {e:.3} |");
        }
        s.push('\n');
    }
    if !r.problems.is_empty() {
        let _ = writeln!(s, "## Problems\n");
        for p in &r.problems {
            let _ = writeln!(s, "- {p}");
        }
    }
    s
}

pub(crate) fn to_json(r: &Report) -> Value {
    let metric = |j: &Judged| {
        json!({
            "key": j.key,
            "case": j.entry.case,
            "value": j.entry.value,
            "unit": j.entry.unit,
            "min": j.entry.min,
            "max": j.entry.max,
            "basis": j.entry.basis,
            "source": j.entry.source,
            "status": j.status.label(),
            "confidence": j.confidence.label(),
            "margin": j.margin,
            "refs": j.refs.iter().map(|x| json!({"id": x.id, "title": x.title, "url": x.url, "kind": x.kind})).collect::<Vec<_>>(),
            "unresolved": j.broken,
        })
    };
    json!({
        "car": r.title,
        "from": r.from,
        "counts": counts(r).iter().map(|(k, v)| (k.label().to_string(), json!(v))).collect::<serde_json::Map<_, _>>(),
        "behaviour_counts": behaviour_counts(r).iter().map(|(k, v)| (k.label().to_string(), json!(v))).collect::<serde_json::Map<_, _>>(),
        "behaviours": r.behaviours.iter().map(|(b, st, members)| json!({
            "name": b.name, "about": b.about, "status": st.label(), "gap": b.gap, "elsewhere": b.elsewhere,
            "metrics": members.iter().map(|&i| r.metrics[i].key.clone()).collect::<Vec<_>>(),
        })).collect::<Vec<_>>(),
        "metrics": r.metrics.iter().map(metric).collect::<Vec<_>>(),
        "parameters": r.params.iter().map(|(k, n)| (k.label().to_string(), json!(n))).collect::<serde_json::Map<_, _>>(),
        "estimates_to_measure": r.estimates.iter().map(|(n, e)| json!({"name": n, "elasticity": e})).collect::<Vec<_>>(),
        "problems": r.problems,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn entry(value: f64, min: Option<f64>, max: Option<f64>, basis: &str, source: &str) -> Entry {
        Entry { value: Some(value), unit: "g".into(), case: "c".into(), min, max, basis: Some(basis.into()), source: Some(source.into()) }
    }

    #[test]
    fn patterns_and_source_ids() {
        assert!(matches("chassis.validation.*", "chassis.validation.mass"));
        assert!(matches("lap.lap_*.steering_all.*", "lap.lap_3.steering_all.peak_nm"));
        assert!(!matches("lap.best", "lap.best_s"));
        assert!(matches("*.zero_to_100", "manoeuvres.acceleration.zero_to_100"));
        assert_eq!(source_ids("S1 art. 13, S2 5.14; not S1x, nor RS3"), vec!["S1", "S2"]);
        assert_eq!(heading_anchor("## Lap time at Zandvoort (APE-351)"), "lap-time-at-zandvoort-ape-351");
    }

    #[test]
    fn an_estimate_inside_its_band_is_plausible_not_validated() {
        assert_eq!(status(&entry(1.3, Some(1.2), Some(1.5), "est", ""), false, true), Status::Plausible);
        assert_eq!(status(&entry(1.3, Some(1.2), Some(1.5), "pub", ""), false, false), Status::Untraced);
        assert_eq!(status(&entry(1.3, Some(1.2), Some(1.5), "pub", ""), true, true), Status::Untraced);
        assert_eq!(status(&entry(1.3, Some(1.2), Some(1.5), "pub", ""), true, false), Status::Validated);
        assert_eq!(status(&entry(1.6, Some(1.2), Some(1.5), "reg", ""), true, false), Status::Failing);
        assert_eq!(status(&entry(1.0, None, None, "", ""), false, false), Status::Unbanded);
        assert_eq!(status(&entry(1.0, Some(1.0), None, "policy", ""), false, false), Status::Behaviour);
        let none = Entry { value: None, ..entry(0.0, Some(0.0), Some(1.0), "est", "") };
        assert_eq!(status(&none, false, false), Status::Failing);
        assert_eq!(Standing::of(&[Status::Validated, Status::Validated]), Standing::Validated);
        assert_eq!(Standing::of(&[Status::Validated, Status::Unbanded]), Standing::Partly);
        assert_eq!(Standing::of(&[Status::Validated, Status::Plausible]), Standing::Partly);
        assert_eq!(Standing::of(&[Status::Plausible, Status::Unbanded]), Standing::Plausible);
        assert_eq!(Standing::of(&[Status::Unbanded]), Standing::Unvalidated);
        assert_eq!(Standing::of(&[]), Standing::Unvalidated);
        assert_eq!(confidence("pub", "listings (low confidence)", &[]), Confidence::Low);
        assert_eq!(confidence("est", "", &[]), Confidence::Low);
        assert_eq!(margin(&entry(1.35, Some(1.2), Some(1.5), "est", "")).map(|m| (m * 100.0).round()), Some(50.0));
    }

    #[test]
    fn the_approved_reference_is_fully_traced_and_covered() {
        let root = super::super::root();
        let spec = CarSpec::resolve(&root, car::DEFAULT_CAR).expect("the FF1600");
        let (trace, prov) = load_inputs(&root, &spec).expect("inputs");
        let mut metrics = reference_metrics(&root, &spec).expect("reference");
        let lap = grip_lap(&root, &spec, "out/validation/test", false).expect("lap band");
        assert_eq!(lap.len(), 1, "the FF1600 has a lap band at its track");
        metrics.extend(lap);
        let r = judge(&root, "test", metrics, &trace, &prov, params(&root.join("data"), &prov).expect("params"), Vec::new());
        assert!(r.problems.is_empty(), "{:#?}", r.problems);
        let orphans: Vec<&str> = r.orphans.iter().map(|&i| r.metrics[i].key.as_str()).collect();
        assert!(orphans.is_empty(), "banded metrics in no behaviour: {orphans:?}");
        for j in r.metrics.iter().filter(|j| matches!(j.entry.basis.as_deref(), Some("reg" | "pub"))) {
            assert!(!j.refs.is_empty(), "{}: a {} band with no traced source", j.key, j.entry.basis.as_deref().unwrap_or(""));
        }
        let failing: Vec<&str> = r.metrics.iter().filter(|j| j.status == Status::Failing).map(|j| j.key.as_str()).collect();
        assert!(failing.is_empty(), "{failing:?}");
        let md = markdown(&r);
        assert!(md.contains("## Plausible only: not validated"));
        assert!(r.behaviours.iter().any(|(_, s, _)| *s == Standing::Unvalidated), "the gaps are listed");
    }
}
