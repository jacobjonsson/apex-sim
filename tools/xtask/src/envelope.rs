use apex_evidence::{Artifact, Check, Metric, Provenance, Report, Source, SourceKind, Status, Threshold, shell_join};
use serde::Deserialize;
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, Stdio};
use std::time::Instant;
use super::car::{self, CarSpec, DEFAULT_CAR};
use super::refs::Approved;
use super::{cargo, root, round, run_logged, tail, read_log};

const OUT: &str = "out/envelope";
const EVIDENCE: &str = "out/evidence";

pub(crate) const LAPS: usize = 3;
pub(crate) const AIR_C: f64 = 20.0;
pub(crate) const ROAD_C: f64 = 25.0;
pub(crate) const KERB_ONTO: f64 = 0.4;
const TRACK_PARTS: [&str; 4] = [".toml", ".height", ".ground", ".scenery.toml"];

const REL_TOL: f64 = 1e-9;

const USAGE: &str = "usage: cargo xtask envelope [--car ID] [--twice] [--save] [--bands-only] [--only CASE[,CASE]]
       cargo xtask envelope --list

  Runs a car's frozen validation cases headless and checks their numbers
  against its reference envelope, data/reference/<ID>_v<N>.toml (the
  highest N) as approved on main. The reference's header names the car
  file, the track and the scenarios; the tires and wheels are the car
  file's, the manoeuvre bands data/targets/manoeuvres/<ID>.toml.
  cases: chassis, manoeuvres, tire_front, tire_rear, hands_off, parking, lap,
         lap_kerbs, scenarios
  --car ID  the car: its file's name without _placeholder (default ff1600).
            A car with no reference yet needs review; --save writes its
            first, data/reference/<ID>_v1.toml, at Zandvoort with the
            quick scenarios data/scenarios/<ID>_*.toml whose `car` is it
  --list    print the ids of the cars that have a reference, one a line
  --twice   run every case twice; fail unless both runs agree exactly
  --save    write this run as the working tree's reference (needs review)
  --bands-only  judge the bands, the frozen inputs and the missing metrics,
            and list the values that moved without asking for review
  --only    just these cases (the rest of the reference is not judged)

Results: out/envelope/<ID>/result.json, out/envelope/<ID>/envelope.md, logs
under out/envelope/<ID>/run-N/, an evidence bundle. Exit 0 pass, 1 fail,
3 needs review.";

pub(crate) fn out_dir(id: &str) -> String {
    format!("{OUT}/{id}")
}

pub(crate) fn command(spec: &CarSpec, extra: &[&str]) -> String {
    let mut v = vec!["cargo", "xtask", "envelope"];
    if spec.id != DEFAULT_CAR {
        v.extend(["--car", spec.id.as_str()]);
    }
    v.extend(extra);
    v.join(" ")
}

pub(crate) const CASES: [&str; 9] = ["chassis", "manoeuvres", "tire_front", "tire_rear", "hands_off", "parking", "lap", "lap_kerbs", "scenarios"];

#[derive(Debug, Default)]
struct Options {
    args: Vec<String>,
    car: String,
    twice: bool,
    save: bool,
    bands_only: bool,
    only: Option<Vec<String>>,
}

impl Options {
    fn parse(args: &[String]) -> Result<Self, String> {
        let (car, rest) = car::parse_car(args)?;
        let mut o = Self { args: args.to_vec(), car, ..Self::default() };
        let mut it = rest.iter();
        while let Some(a) = it.next() {
            match a.as_str() {
                "--twice" => o.twice = true,
                "--save" => o.save = true,
                "--bands-only" => o.bands_only = true,
                "--only" => {
                    let cases: Vec<String> = it.next().ok_or("--only needs a list of cases")?.split(',').map(|s| s.trim().to_string()).collect();
                    if let Some(bad) = cases.iter().find(|c| !CASES.contains(&c.as_str())) {
                        return Err(format!("--only: no case {bad:?} (cases: {})", CASES.join(", ")));
                    }
                    o.only = Some(cases);
                }
                other => return Err(format!("unknown option {other:?}")),
            }
        }
        if o.save && o.bands_only {
            return Err("--save or --bands-only, not both".into());
        }
        if o.save && o.only.is_some() {
            return Err("--save writes the whole reference: not with --only".into());
        }
        Ok(o)
    }

    fn wants(&self, case: &str) -> bool {
        self.only.as_ref().is_none_or(|o| o.iter().any(|c| c == case))
    }
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Entry {
    #[serde(default)]
    pub(crate) value: Option<f64>,
    pub(crate) unit: String,
    pub(crate) case: String,
    #[serde(default)]
    pub(crate) min: Option<f64>,
    #[serde(default)]
    pub(crate) max: Option<f64>,
    #[serde(default)]
    pub(crate) basis: Option<String>,
    #[serde(default)]
    pub(crate) source: Option<String>,
}

impl Entry {
    fn banded(&self) -> bool {
        self.min.is_some() || self.max.is_some()
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Reference {
    pub(crate) version: String,
    pub(crate) car: String,
    pub(crate) track: String,
    pub(crate) saved: String,
    pub(crate) commit: String,
    pub(crate) conditions: Conditions,
    pub(crate) cases: BTreeMap<String, String>,
    pub(crate) inputs: BTreeMap<String, String>,
    pub(crate) metrics: BTreeMap<String, Entry>,
}

#[derive(Debug, Clone, PartialEq, Deserialize, serde::Serialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct Conditions {
    pub(crate) air_c: f64,
    pub(crate) road_c: f64,
    pub(crate) surface: String,
    pub(crate) fuel_l: f64,
    pub(crate) pads: String,
    pub(crate) brakes: String,
    pub(crate) tires: String,
    pub(crate) robot: String,
    pub(crate) laps: usize,
    pub(crate) scenarios: Vec<String>,
}

fn conditions(spec: &CarSpec) -> Conditions {
    Conditions {
        air_c: AIR_C,
        road_c: ROAD_C,
        surface: "dry".into(),
        fuel_l: 0.0,
        pads: "new (12 mm), the fluid fresh".into(),
        brakes: "at ambient".into(),
        tires: "at ambient, thermal grip on, Magic Formula".into(),
        robot: "the default robot driver and racing line".into(),
        laps: LAPS,
        scenarios: spec.scenarios.clone(),
    }
}

fn case_commands(spec: &CarSpec, root: &Path) -> BTreeMap<String, String> {
    let s = |v: &[&str]| shell_join(v);
    let laps = LAPS.to_string();
    let (air, road, onto) = (AIR_C.to_string(), ROAD_C.to_string(), KERB_ONTO.to_string());
    let [(front_tire, front_wheel), (rear_tire, rear_wheel)] = spec.tire_files(root);
    let (car, track, scenarios) = (spec.car.as_str(), spec.track.as_str(), spec.scenarios.join(","));
    BTreeMap::from([
        ("chassis".into(), s(&["cargo", "run", "--release", "-p", "apex-chassis-rig", "--", car, "--summary", "FILE"])),
        ("manoeuvres".into(), s(&["cargo", "run", "--release", "-p", "apex-chassis-rig", "--", "manoeuvres", car, "OUT_DIR", "--summary", "FILE"])),
        ("tire_front".into(), s(&["cargo", "run", "--release", "-p", "apex-tire-rig", "--", &front_tire, &front_wheel, "OUT_DIR", "--car", car, "--summary", "FILE"])),
        ("tire_rear".into(), s(&["cargo", "run", "--release", "-p", "apex-tire-rig", "--", &rear_tire, &rear_wheel, "OUT_DIR", "--car", car, "--summary", "FILE"])),
        ("hands_off".into(), s(&["cargo", "run", "--release", "-p", "apex-ffb-replay", "--", "hands-off", "--car", car, "--summary", "FILE"])),
        ("parking".into(), s(&["cargo", "run", "--release", "-p", "apex-ffb-replay", "--", "parking", "--car", car, "--summary", "FILE"])),
        ("lap".into(), s(&["cargo", "run", "--release", "-p", "apex-drive", "--", "lap", &laps, "--car", car, "--track", track, "--ambient", &air, "--track-temp", &road, "--summary", "FILE"])),
        ("lap_kerbs".into(), s(&["cargo", "run", "--release", "-p", "apex-drive", "--", "lap", &laps, "--car", car, "--track", track, "--ambient", &air, "--track-temp", &road, "--kerbs", &onto, "--summary", "FILE"])),
        ("scenarios".into(), s(&["cargo", "run", "--release", "-p", "apex-drive", "--", "scenario", &scenarios, "--trace", "DIR"])),
    ])
}

pub(crate) fn main(args: &[String]) -> ExitCode {
    if args.iter().any(|a| a == "--help" || a == "-h") {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    if args.iter().any(|a| a == "--list") {
        for id in car::with_reference(&root()) {
            println!("{id}");
        }
        return ExitCode::SUCCESS;
    }
    let o = match Options::parse(args) {
        Ok(o) => o,
        Err(e) => {
            eprintln!("xtask envelope: {e}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    let root = root();
    if let Err(e) = std::env::set_current_dir(&root) {
        eprintln!("xtask envelope: cannot enter {}: {e}", root.display());
        return ExitCode::FAILURE;
    }
    let spec = match CarSpec::resolve(&root, &o.car) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("xtask envelope: {e}");
            return ExitCode::from(2);
        }
    };
    let out = out_dir(&spec.id);
    let reference_path = spec.reference.clone();
    let started = Instant::now();
    let started_utc = apex_evidence::utc_now();
    let provenance = Provenance::collect("main");
    let approved = Approved::of(provenance.reference_commit.as_deref());
    let _ = fs::remove_dir_all(&out);
    if let Err(e) = fs::create_dir_all(&out) {
        eprintln!("xtask envelope: cannot create {out}: {e}");
        return ExitCode::FAILURE;
    }
    if !spec.has_reference {
        println!("envelope: {} has no reference envelope yet ({reference_path}); `{}` writes its first", spec.title(), command(&spec, &["--save"]));
    }

    print!("envelope: {} ({}), building the rigs and drive (release) ... ", spec.title(), spec.car);
    let _ = std::io::Write::flush(&mut std::io::stdout());
    let exes = match build(&format!("{out}/build.log")) {
        Ok(e) => e,
        Err(e) => {
            println!("FAIL\n{e}");
            return ExitCode::FAILURE;
        }
    };
    println!("ok");

    let runs = if o.twice { 2 } else { 1 };
    let mut measured: Vec<Run> = Vec::new();
    for k in 1..=runs {
        println!("run {k} of {runs}:");
        measured.push(run_cases(&o, &exes, k, &spec, &out, &root));
    }
    let now = &measured[0];

    let mut checks = Vec::new();
    let approved_text = approved.text(&reference_path);
    let tree_text = fs::read_to_string(&reference_path).ok().map(|t| t.replace("\r\n", "\n"));
    let mut ref_check = Check::new("envelope.reference");
    let reference = match (&approved_text, &tree_text) {
        (Some(a), _) => match toml::from_str::<Reference>(a) {
            Ok(r) => {
                ref_check.summary = format!("{} saved {} at {}, approved at {}", r.version, r.saved, r.commit, approved.short());
                if tree_text.as_deref().map(str::trim_end) != Some(a.trim_end()) {
                    ref_check.review.push(format!("{reference_path} differs on this branch from main ({}): the approved one judges this run", approved.short()));
                }
                Some(r)
            }
            Err(e) => {
                ref_check.failure = Some(format!("{reference_path} at {}: {e}", approved.short()));
                None
            }
        },
        (None, Some(t)) => {
            ref_check.review.push(match &approved.commit {
                Some(c) => format!("{reference_path} is not on main ({}): judged against the working tree's copy, which needs approval", &c[..c.len().min(10)]),
                None => format!("no approved references (no `main`): judged against the working tree's {reference_path}"),
            });
            match toml::from_str::<Reference>(t) {
                Ok(r) => {
                    ref_check.summary = format!("{} saved {} at {} (working tree, not approved)", r.version, r.saved, r.commit);
                    Some(r)
                }
                Err(e) => {
                    ref_check.failure = Some(format!("{reference_path}: {e}"));
                    None
                }
            }
        }
        (None, None) => {
            ref_check.review.push(format!("no {reference_path}: {} has no reference envelope yet, nothing to judge against (`{}` writes its first)", spec.title(), command(&spec, &["--save"])));
            ref_check.summary = "no reference".into();
            None
        }
    };
    let failed = ref_check.failure.is_some();
    ref_check.settle(failed);
    checks.push(ref_check);

    let inputs = input_digests(&spec, &root);
    let conditions = conditions(&spec);
    let mut input_check = Check::new("envelope.inputs");
    input_check.inputs = json!({ "car": spec.car, "track": spec.track, "conditions": conditions });
    if let Some(r) = &reference {
        for (path, hash) in &inputs {
            match r.inputs.get(path) {
                Some(h) if h == hash => {}
                Some(_) => input_check.review.push(format!("{path} changed since the reference was saved")),
                None => input_check.review.push(format!("{path} is not in the reference")),
            }
        }
        for path in r.inputs.keys().filter(|p| !inputs.contains_key(*p)) {
            input_check.review.push(format!("{path} was in the reference and is gone"));
        }
        for (case, cmd) in case_commands(&spec, &root) {
            if r.cases.get(&case) != Some(&cmd) {
                input_check.review.push(format!("case {case} runs {cmd:?}, the reference's ran {:?}", r.cases.get(&case)));
            }
        }
        if r.conditions != conditions {
            input_check.review.push(format!("the conditions changed: reference {:?}, now {conditions:?}", r.conditions));
        }
        if r.car != spec.car || r.track != spec.track {
            input_check.review.push(format!("the reference is {} at {}, this run {} at {}", r.car, r.track, spec.car, spec.track));
        }
    }
    input_check.summary = if input_check.review.is_empty() { format!("{} frozen files unchanged", inputs.len()) } else { format!("{} of {} frozen inputs changed", input_check.review.len(), inputs.len()) };
    let unused: Vec<&String> = spec.found_scenarios.iter().filter(|n| !spec.scenarios.contains(n)).collect();
    if !unused.is_empty() {
        println!("envelope: scenarios for {} that are not envelope cases (its reference's conditions.scenarios): {}", spec.title(), unused.iter().map(|s| s.as_str()).collect::<Vec<_>>().join(", "));
    }
    input_check.details = json!({ "sha256": inputs, "scenarios_not_in_envelope": unused });
    input_check.settle(false);
    checks.push(input_check);

    if o.twice {
        let mut c = Check::new("envelope.determinism");
        let (a, b) = (&measured[0].metrics, &measured[1].metrics);
        let mut differ: Vec<String> = Vec::new();
        for (name, e) in a {
            match b.get(name) {
                Some(f) if same_bits(e.value, f.value) => {}
                Some(f) => differ.push(format!("{name}: {:?} then {:?}", e.value, f.value)),
                None => differ.push(format!("{name}: only in run 1")),
            }
        }
        differ.extend(b.keys().filter(|n| !a.contains_key(*n)).map(|n| format!("{n}: only in run 2")));
        c.metrics.push(Metric::judged("metrics_that_differ", Some(differ.len() as f64), "count", Threshold::at_most(0.0, Source::new(SourceKind::Policy, "deterministic cases agree bit for bit"))));
        c.summary = format!("{} metrics, {} differ between two runs", a.len(), differ.len());
        if !differ.is_empty() {
            c.failure = Some(differ.iter().take(20).cloned().collect::<Vec<_>>().join("\n"));
        }
        c.rerun = Some(command(&spec, &["--twice"]));
        c.settle(false);
        checks.push(c);
    }

    for case in CASES.iter().filter(|c| o.wants(c)) {
        checks.push(judge_case(case, now, reference.as_ref(), &approved, o.bands_only, &spec));
    }

    if o.save {
        let mut c = Check::new("envelope.save");
        match save(&spec, &root, now, &inputs, &provenance.short_commit()) {
            Ok(()) => {
                c.summary = format!("wrote {reference_path} ({} metrics)", now.metrics.len());
                c.review.push(format!("{reference_path} saved from this run: it judges later runs once approved on main (data/verify/references.toml must govern it)"));
            }
            Err(e) => c.failure = Some(e),
        }
        let failed = c.failure.is_some();
        c.settle(failed);
        checks.push(c);
    }

    let md = markdown(&spec, now, reference.as_ref());
    let _ = fs::write(format!("{out}/envelope.md"), &md);
    let config = json!({ "car_id": spec.id, "twice": o.twice, "save": o.save, "bands_only": o.bands_only, "only": o.only, "reference": reference_path, "version": spec.version, "conditions": conditions });
    let command = shell_join(&["cargo", "xtask", "envelope"].into_iter().map(String::from).chain(o.args.iter().cloned()).collect::<Vec<_>>());
    let mut report = Report::new("xtask envelope", command, started_utc, round(started.elapsed().as_secs_f64(), 1), config, provenance, checks);
    let bundle = apex_evidence::bundle::write(&mut report, Path::new("."), Path::new(EVIDENCE), &format!("envelope-{}", spec.id), apex_evidence::bundle::keep());
    let path = format!("{out}/result.json");
    if let Err(e) = fs::write(&path, report.to_json()) {
        eprintln!("xtask envelope: cannot write {path}: {e}");
    }
    println!();
    for c in &report.checks {
        println!("  {:<22} {:<12} {}", c.id, c.status.word(), c.summary);
    }
    println!("  {:<22} {:<12} {path}, {out}/envelope.md", "total", report.status.word());
    if let Ok((_, dir)) = &bundle {
        println!("  evidence               {} (`cargo xtask report {path}`)", apex_evidence::slash(dir));
    }
    for c in report.checks.iter().filter(|c| c.status != Status::Pass) {
        println!("\n--- {} {} ---", c.id, c.status.word());
        if let Some(f) = &c.failure {
            println!("{}", f.trim_end());
        }
        for r in c.review.iter().take(25) {
            println!("review: {r}");
        }
        if c.review.len() > 25 {
            println!("review: ... and {} more (result.json)", c.review.len() - 25);
        }
        if let Some(r) = &c.rerun {
            println!("rerun: {r}");
        }
    }
    println!("envelope: {} {}", spec.title(), report.status.word());
    ExitCode::from(report.status.exit_code())
}

fn same_bits(a: Option<f64>, b: Option<f64>) -> bool {
    match (a, b) {
        (Some(x), Some(y)) => x.to_bits() == y.to_bits(),
        (None, None) => true,
        _ => false,
    }
}

pub(crate) fn agrees(then: Option<f64>, now: Option<f64>) -> bool {
    match (then, now) {
        (Some(a), Some(b)) => (a - b).abs() <= REL_TOL * a.abs().max(b.abs()).max(1e-12),
        (None, None) => true,
        _ => false,
    }
}

struct Exes {
    chassis: PathBuf,
    tire: PathBuf,
    ffb: PathBuf,
    drive: PathBuf,
}

fn build(log: &str) -> Result<Exes, String> {
    let out = cargo()
        .args(["build", "--release", "-p", "apex-chassis-rig", "-p", "apex-tire-rig", "-p", "apex-ffb-replay", "-p", "apex-drive", "--message-format=json-render-diagnostics"])
        .stdin(Stdio::null())
        .stderr(Stdio::piped())
        .output()
        .map_err(|e| format!("could not start cargo: {e}"))?;
    let stderr = String::from_utf8_lossy(&out.stderr).to_string();
    let _ = fs::write(log, &stderr);
    let exe = |name: &str| {
        String::from_utf8_lossy(&out.stdout)
            .lines()
            .filter_map(|l| serde_json::from_str::<Value>(l).ok())
            .filter(|m| m["reason"] == "compiler-artifact" && m["target"]["name"] == name)
            .find_map(|m| m["executable"].as_str().map(PathBuf::from))
    };
    if !out.status.success() {
        return Err(tail(&stderr.lines().map(str::to_string).collect::<Vec<_>>(), 30));
    }
    match (exe("chassis-rig"), exe("tire-rig"), exe("ffb-replay"), exe("drive")) {
        (Some(chassis), Some(tire), Some(ffb), Some(drive)) => Ok(Exes { chassis, tire, ffb, drive }),
        _ => Err(format!("an executable is missing from the build (log: {log})")),
    }
}

#[derive(Debug, Default)]
struct Run {
    metrics: BTreeMap<String, Entry>,
    cases: BTreeMap<String, CaseRun>,
}

#[derive(Debug, Default)]
struct CaseRun {
    ok: bool,
    seconds: f64,
    log: String,
    summary: String,
    failure: Option<String>,
}

fn run_cases(o: &Options, exes: &Exes, k: usize, spec: &CarSpec, out: &str, root: &Path) -> Run {
    let dir = format!("{out}/run-{k}");
    let _ = fs::create_dir_all(&dir);
    let mut run = Run::default();
    let laps = LAPS.to_string();
    let (air, road, onto) = (AIR_C.to_string(), ROAD_C.to_string(), KERB_ONTO.to_string());
    let scenarios = spec.scenarios.join(",");
    let tires = spec.tire_files(root);
    let (car, track) = (spec.car.as_str(), spec.track.as_str());
    for case in CASES.iter().filter(|c| o.wants(c)) {
        let log = format!("{dir}/{case}.log");
        let summary = format!("{dir}/{case}.json");
        let _ = fs::remove_file(&summary);
        let t0 = Instant::now();
        print!("  {case:<11} ... ");
        let _ = std::io::Write::flush(&mut std::io::stdout());
        let (exe, args): (&Path, Vec<String>) = match *case {
            "chassis" => (&exes.chassis, vec![car.into(), format!("{dir}/chassis-rig"), "--summary".into(), summary.clone()]),
            "manoeuvres" => (&exes.chassis, vec!["manoeuvres".into(), car.into(), format!("{dir}/manoeuvres"), "--summary".into(), summary.clone()]),
            "tire_front" | "tire_rear" => {
                let (end, (tire, wheel)) = if *case == "tire_front" { ("front", &tires[0]) } else { ("rear", &tires[1]) };
                (&exes.tire, vec![tire.clone(), wheel.clone(), format!("{dir}/tire-rig-{end}"), "--car".into(), car.into(), "--summary".into(), summary.clone()])
            }
            "hands_off" => (&exes.ffb, vec!["hands-off".into(), "--car".into(), car.into(), "--summary".into(), summary.clone()]),
            "parking" => (&exes.ffb, vec!["parking".into(), "--car".into(), car.into(), "--summary".into(), summary.clone()]),
            "lap" => (&exes.drive, ["lap", &laps, "--car", car, "--track", track, "--ambient", &air, "--track-temp", &road, "--record", &format!("{dir}/lap.replay"), "--summary", &summary].iter().map(|s| s.to_string()).collect()),
            "lap_kerbs" => (
                &exes.drive,
                ["lap", &laps, "--car", car, "--track", track, "--ambient", &air, "--track-temp", &road, "--kerbs", &onto, "--record", &format!("{dir}/lap_kerbs.replay"), "--summary", &summary].iter().map(|s| s.to_string()).collect(),
            ),
            _ => (&exes.drive, vec!["scenario".into(), scenarios.clone(), "--trace".into(), format!("{dir}/scenario")]),
        };
        let mut cmd = Command::new(exe);
        cmd.args(&args);
        let ok = run_logged(&mut cmd, &log);
        let doc_path = if *case == "scenarios" { format!("{dir}/scenario/result.json") } else { summary.clone() };
        let doc = fs::read_to_string(&doc_path).ok().and_then(|s| serde_json::from_str::<Value>(&s).ok());
        let found = doc.as_ref().map(|d| flatten(case, d)).unwrap_or_default();
        let n = found.len();
        run.metrics.extend(found);
        let seconds = t0.elapsed().as_secs_f64();
        let failure = (!ok || doc.is_none()).then(|| format!("{} (log: {log})\n{}", if doc.is_none() { "no summary" } else { "exited with an error" }, tail(&read_log(&log), 12)));
        println!("{} {n} metrics in {seconds:.0} s", if failure.is_none() { "ok" } else { "FAILED" });
        run.cases.insert(case.to_string(), CaseRun { ok: failure.is_none(), seconds, log, summary: doc_path, failure });
    }
    run
}

pub(crate) fn flatten(case: &str, doc: &Value) -> BTreeMap<String, Entry> {
    let mut m = BTreeMap::new();
    let mut put = |name: String, value: Option<f64>, unit: &str| {
        m.insert(format!("{case}.{name}"), Entry { value, unit: unit.into(), case: case.into(), min: None, max: None, basis: None, source: None });
    };
    match case {
        "lap" | "lap_kerbs" => {
            let session = &doc["sessions"][0];
            put("valid_laps".into(), session["valid"].as_f64(), "count");
            put("best".into(), session["best_s"].as_f64(), "s");
            for lap in session["laps"].as_array().into_iter().flatten() {
                let k = lap["lap"].as_u64().unwrap_or(0);
                let p = format!("lap_{k}");
                put(format!("{p}.time"), lap["time_s"].as_f64(), "s");
                put(format!("{p}.valid"), lap["valid"].as_bool().map(f64::from), "bool");
                for (j, s) in lap["sectors_s"].as_array().into_iter().flatten().enumerate() {
                    put(format!("{p}.sector_{}", j + 1), s.as_f64(), "s");
                }
                for part in ["all", "kerb"] {
                    let st = &lap["steering"][part];
                    for (key, unit) in [
                        ("steps", "count"),
                        ("peak_nm", "N m"),
                        ("p99_nm", "N m"),
                        ("mean_nm", "N m"),
                        ("peak_slew_nm_s", "N m/s"),
                        ("peak_slew_at_s", "s"),
                        ("peak_slew_at_m", "m"),
                        ("p99_slew_nm_s", "N m/s"),
                        ("max_step_10ms_nm", "N m"),
                        ("max_step_at_s", "s"),
                        ("max_step_at_m", "m"),
                        ("spikes", "count"),
                    ] {
                        put(format!("{p}.steering_{part}.{key}"), st[key].as_f64(), unit);
                    }
                }
                let th = &lap["thermal"];
                for (key, unit) in [
                    ("tire_surface_c", "degC"),
                    ("tire_carcass_c", "degC"),
                    ("tire_pressure_kpa", "kPa"),
                    ("thermal_grip", "-"),
                    ("lowest_thermal_grip", "-"),
                    ("disc_mean_c", "degC"),
                    ("disc_hottest_c", "degC"),
                ] {
                    for (axle, i) in [("front", 0), ("rear", 1)] {
                        put(format!("{p}.{key}_{axle}"), th[key][i].as_f64(), unit);
                    }
                }
            }
        }
        "scenarios" => {
            for c in doc["checks"].as_array().into_iter().flatten() {
                let id = c["id"].as_str().unwrap_or("?");
                let name = id.strip_prefix("scenario.").unwrap_or(id).split(".seed-").next().unwrap_or(id).to_string();
                for x in c["metrics"].as_array().into_iter().flatten() {
                    let metric = slug(x["name"].as_str().unwrap_or("?"));
                    let key = format!("{case}.{name}.{metric}");
                    let t = &x["threshold"];
                    let (min, max) = (t["min"].as_f64(), t["max"].as_f64());
                    let kind = t["source"]["kind"].as_str();
                    let source = t["source"]["reference"].as_str().map(|r| match t["source"]["note"].as_str() {
                        Some(n) => format!("{r}: {n}"),
                        None => r.to_string(),
                    });
                    m.insert(key, Entry { value: x["value"].as_f64(), unit: x["unit"].as_str().unwrap_or("").into(), case: case.into(), min, max, basis: kind.map(basis_of_kind), source });
                }
            }
        }
        _ => {
            for x in doc["metrics"].as_array().into_iter().flatten() {
                let t = &x["target"];
                let name = x["name"].as_str().unwrap_or("?");
                let key = if name.starts_with(&format!("{case}.")) { name.to_string() } else { format!("{case}.{name}") };
                m.insert(
                    key,
                    Entry {
                        value: x["value"].as_f64(),
                        unit: x["unit"].as_str().unwrap_or("").into(),
                        case: case.into(),
                        min: t["min"].as_f64(),
                        max: t["max"].as_f64(),
                        basis: t["basis"].as_str().map(String::from),
                        source: t["source"].as_str().map(String::from),
                    },
                );
            }
        }
    }
    if case == "lap_kerbs" {
        for (_, e) in m.iter_mut().filter(|(k, _)| k.ends_with(".steering_kerb.steps")) {
            e.min = Some(1.0);
            e.basis = Some("policy".into());
            e.source = Some("tools/xtask/src/envelope.rs#lap_kerbs: the case happened, a front wheel on a kerb".into());
        }
    }
    m
}

fn basis_of_kind(kind: &str) -> String {
    match kind {
        "regulatory" => "reg",
        "published" => "pub",
        "estimated" => "est",
        "measured" => "measured",
        other => other,
    }
    .into()
}

fn source_kind(basis: Option<&str>) -> SourceKind {
    match basis {
        Some("reg") => SourceKind::Regulatory,
        Some("pub") => SourceKind::Published,
        Some("est") => SourceKind::Estimated,
        Some("measured") => SourceKind::Measured,
        Some("baseline") => SourceKind::Baseline,
        Some("policy") => SourceKind::Policy,
        _ => SourceKind::Mixed,
    }
}

pub(crate) fn slug(s: &str) -> String {
    let mut out = String::new();
    for c in s.chars() {
        if c.is_ascii_alphanumeric() {
            out.push(c.to_ascii_lowercase());
        } else if !out.ends_with('_') {
            out.push('_');
        }
    }
    out.trim_matches('_').to_string()
}

fn judge_case(case: &str, now: &Run, reference: Option<&Reference>, approved: &Approved, bands_only: bool, spec: &CarSpec) -> Check {
    let mut c = Check::new(format!("envelope.{case}"));
    let run = now.cases.get(case);
    c.seconds = run.map(|r| round(r.seconds, 1));
    if let Some(r) = run {
        c.evidence = vec![Artifact::new("log", &r.log), Artifact::new("summary", &r.summary)];
        c.failure.clone_from(&r.failure);
    }
    c.rerun = Some(command(spec, &["--only", case]));
    let mine: BTreeMap<&String, &Entry> = now.metrics.iter().filter(|(_, e)| e.case == case).collect();
    let (mut moved, mut added, mut missing, mut out_of_band) = (Vec::new(), Vec::new(), Vec::new(), 0);
    let revision = approved.commit.clone();
    if let Some(r) = reference {
        for (name, then) in r.metrics.iter().filter(|(_, e)| e.case == case) {
            let Some(e) = mine.get(name) else {
                missing.push(name.clone());
                continue;
            };
            if then.banded() {
                let source = Source::new(source_kind(then.basis.as_deref()), format!("{}#{name}", spec.reference)).at(revision.clone()).note(then.source.clone().unwrap_or_default());
                let t = Threshold { min: then.min, max: then.max, source };
                let m = Metric::judged(name.as_str(), e.value, &e.unit, t);
                out_of_band += usize::from(m.status == Some(Status::Fail));
                c.metrics.push(m);
            }
            if !agrees(then.value, e.value) {
                moved.push(format!("{name}: {} -> {} {}", show(then.value), show(e.value), e.unit));
            } else if (then.min, then.max) != (e.min, e.max) && (e.min.is_some() || e.max.is_some()) {
                moved.push(format!("{name}: its band {:?}..{:?} where measured, {:?}..{:?} in the reference", e.min, e.max, then.min, then.max));
            }
        }
        added.extend(mine.keys().filter(|n| !r.metrics.contains_key(**n)).map(|n| n.to_string()));
    }
    if !missing.is_empty() {
        let list = missing.iter().take(10).cloned().collect::<Vec<_>>().join(", ");
        let more = if missing.len() > 10 { format!(" and {} more", missing.len() - 10) } else { String::new() };
        let msg = format!("{} reference metrics not measured: {list}{more}", missing.len());
        c.failure = Some(c.failure.take().map_or(msg.clone(), |f| format!("{f}\n{msg}")));
    }
    if !bands_only {
        c.review.extend(moved.iter().map(|m| format!("moved from the reference: {m}")));
    }
    c.review.extend(added.iter().map(|n| format!("not in the reference: {n}")));
    c.details = json!({ "metrics": mine.len(), "moved": moved.len(), "added": added.len(), "missing": missing.len(), "out_of_band": out_of_band, "bands_only": bands_only, "moved_values": if bands_only { moved.clone() } else { Vec::new() } });
    c.summary = format!(
        "{} metrics, {} banded ({} out of band), {} moved{}, {} new, {} missing",
        mine.len(),
        c.metrics.len(),
        out_of_band,
        moved.len(),
        if bands_only { " (not judged, --bands-only)" } else { "" },
        added.len(),
        missing.len()
    );
    let failed = run.is_none_or(|r| !r.ok) || !missing.is_empty();
    c.settle(failed);
    c
}

fn show(v: Option<f64>) -> String {
    v.map_or("none".into(), |v| format!("{v:.6}"))
}

fn input_digests(spec: &CarSpec, root: &Path) -> BTreeMap<String, String> {
    let exists = |f: &String| root.join(f).is_file();
    let mut files: Vec<String> = vec![format!("data/{}", spec.car)];
    files.extend(Some(format!("data/{}", apex_vehicle::provenance::path_for(&spec.car))).filter(exists));
    for (tire, wheel) in spec.tire_files(root) {
        files.extend([tire, wheel]);
    }
    files.extend(Some(format!("data/targets/manoeuvres/{}.toml", spec.id)).filter(exists));
    let mut tracks = vec![spec.track.clone()];
    for name in &spec.scenarios {
        files.push(format!("data/scenarios/{name}.toml"));
        match car::scenario_file(root, name).map(|f| f.track) {
            Some(t) if t.ends_with(".toml") => files.push(format!("data/{t}")),
            Some(t) => tracks.push(t),
            None => {}
        }
    }
    for t in tracks {
        files.extend(TRACK_PARTS.iter().enumerate().map(|(i, part)| (i, format!("data/tracks/{t}{part}"))).filter(|(i, f)| *i == 0 || exists(f)).map(|(_, f)| f));
    }
    files.sort();
    files.dedup();
    files
        .into_iter()
        .map(|f| {
            let hash = fs::read(root.join(&f)).map_or_else(|e| format!("unreadable: {e}"), |b| apex_evidence::sha256::of_bytes(&normalized(b)));
            (f, hash)
        })
        .collect()
}

fn normalized(bytes: Vec<u8>) -> Vec<u8> {
    if bytes.contains(&0) || !bytes.windows(2).any(|w| w == b"\r\n") {
        return bytes;
    }
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'\r' && bytes.get(i + 1) == Some(&b'\n') {
            i += 1;
            continue;
        }
        out.push(bytes[i]);
        i += 1;
    }
    out
}

fn toml_str(s: &str) -> String {
    toml::Value::String(s.to_string()).to_string()
}

fn toml_num(v: f64) -> String {
    if v.is_nan() {
        "nan".into()
    } else if v.is_infinite() {
        if v > 0.0 { "inf".into() } else { "-inf".into() }
    } else {
        format!("{v:?}")
    }
}

pub(crate) fn reference_text(spec: &CarSpec, root: &Path, metrics: &BTreeMap<String, Entry>, inputs: &BTreeMap<String, String>, commit: &str, saved: &str) -> String {
    let mut s = String::new();
    let _ = writeln!(
        s,
        "# The {} reference envelope (APE-372; tools/xtask/src/envelope.rs).
#
# Written by `cargo xtask envelope --save`; `cargo xtask envelope` runs the
# cases below and judges every metric against this file as approved on
# main. A value outside its band (min / max, with its basis: reg, pub, est
# or a scenario source's kind) fails; a value that moved from here
# (relative {REL_TOL:e}: the cases are deterministic), a new metric or a
# changed input (by SHA-256) needs review. Values with no band are the V1
# car's baseline: our own numbers, not truth.
#
# This file is governed (data/verify/references.toml): a change needs review.
",
        spec.title()
    );
    let _ = writeln!(s, "version = {}", toml_str(&spec.version));
    let _ = writeln!(s, "car = {}", toml_str(&spec.car));
    let _ = writeln!(s, "track = {}", toml_str(&spec.track));
    let _ = writeln!(s, "saved = {}", toml_str(saved));
    let _ = writeln!(s, "commit = {}", toml_str(commit));
    let _ = writeln!(s, "\n[conditions]\n{}", toml::to_string(&conditions(spec)).unwrap_or_default().trim_end());
    let _ = writeln!(s, "\n# What each case runs (FILE, DIR, OUT_DIR: under out/envelope/<id>/run-N).\n[cases]");
    for (k, v) in case_commands(spec, root) {
        let _ = writeln!(s, "{k} = {}", toml_str(&v));
    }
    let _ = writeln!(s, "\n# SHA-256 of each frozen input, CRLF read as LF.\n[inputs]");
    for (k, v) in inputs {
        let _ = writeln!(s, "{} = {}", toml_str(k), toml_str(v));
    }
    let _ = writeln!(s, "\n[metrics]");
    let mut last_case = String::new();
    for (name, e) in metrics {
        if e.case != last_case {
            let _ = writeln!(s, "# {}", e.case);
            last_case.clone_from(&e.case);
        }
        let mut fields = Vec::new();
        if let Some(v) = e.value {
            fields.push(format!("value = {}", toml_num(v)));
        }
        fields.push(format!("unit = {}", toml_str(&e.unit)));
        fields.push(format!("case = {}", toml_str(&e.case)));
        if let Some(v) = e.min {
            fields.push(format!("min = {}", toml_num(v)));
        }
        if let Some(v) = e.max {
            fields.push(format!("max = {}", toml_num(v)));
        }
        if let Some(b) = &e.basis {
            fields.push(format!("basis = {}", toml_str(b)));
        }
        if let Some(src) = &e.source {
            fields.push(format!("source = {}", toml_str(src)));
        }
        let _ = writeln!(s, "{} = {{ {} }}", toml_str(name), fields.join(", "));
    }
    s
}

fn save(spec: &CarSpec, root: &Path, run: &Run, inputs: &BTreeMap<String, String>, commit: &str) -> Result<(), String> {
    if let Some(bad) = run.cases.iter().find(|(_, c)| !c.ok) {
        return Err(format!("not saved: case {} failed", bad.0));
    }
    let text = reference_text(spec, root, &run.metrics, inputs, commit, &super::perf::today());
    toml::from_str::<Reference>(&text).map_err(|e| format!("not saved: the reference would not read back: {e}"))?;
    let path = root.join(&spec.reference);
    if let Some(dir) = path.parent() {
        fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    fs::write(&path, text).map_err(|e| format!("writing {}: {e}", spec.reference))
}

fn markdown(spec: &CarSpec, now: &Run, reference: Option<&Reference>) -> String {
    let mut s = format!("# {} reference envelope ({})\n\n", spec.title(), spec.version);
    let _ = writeln!(s, "Car `{}` at `{}`, air {AIR_C} degC, road {ROAD_C} degC, dry, no fuel, new pads, {LAPS} robot laps.\n", spec.car, spec.track);
    let _ = writeln!(s, "| metric | now | reference | unit | band | basis |\n|---|---:|---:|---|---|---|");
    for (name, e) in &now.metrics {
        let then = reference.and_then(|r| r.metrics.get(name));
        let band = match (e.min, e.max) {
            (None, None) => String::new(),
            (a, b) => format!("{} .. {}", a.map_or(String::new(), |v| format!("{v}")), b.map_or(String::new(), |v| format!("{v}"))),
        };
        let mark = if then.is_some_and(|t| !agrees(t.value, e.value)) { " **moved**" } else { "" };
        let _ = writeln!(
            s,
            "| {name} | {}{mark} | {} | {} | {band} | {} |",
            e.value.map_or("-".into(), fmt),
            then.and_then(|t| t.value).map_or("-".into(), fmt),
            e.unit,
            e.basis.as_deref().unwrap_or("")
        );
    }
    s
}

fn fmt(v: f64) -> String {
    if v != 0.0 && (v.abs() >= 1e5 || v.abs() < 1e-3) { format!("{v:.4e}") } else { format!("{:.4}", round(v, 4)) }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ff1600() -> (CarSpec, std::path::PathBuf) {
        let root = root();
        (CarSpec::resolve(&root, DEFAULT_CAR).expect("the FF1600"), root)
    }

    #[test]
    fn the_ff1600_cases_and_inputs_are_those_of_its_reference() {
        let (spec, root) = ff1600();
        let text = fs::read_to_string(root.join(&spec.reference)).unwrap().replace("\r\n", "\n");
        let r: Reference = toml::from_str(&text).unwrap();
        assert_eq!(case_commands(&spec, &root), r.cases);
        assert_eq!(conditions(&spec), r.conditions);
        let inputs = input_digests(&spec, &root);
        assert_eq!(inputs.keys().collect::<Vec<_>>(), r.inputs.keys().collect::<Vec<_>>());
        assert_eq!(command(&spec, &["--only", "lap"]), "cargo xtask envelope --only lap");
    }

    #[test]
    fn slugs() {
        assert_eq!(slug("0-100 km/h"), "0_100_km_h");
        assert_eq!(slug("wheels on the kerb, longest"), "wheels_on_the_kerb_longest");
    }

    #[test]
    fn agreement_is_relative() {
        assert!(agrees(Some(5.215), Some(5.215 * (1.0 + 1e-12))));
        assert!(!agrees(Some(5.215), Some(5.216)));
        assert!(agrees(None, None));
        assert!(!agrees(Some(0.0), None));
        assert!(agrees(Some(0.0), Some(0.0)));
    }

    #[test]
    fn crlf_reads_as_lf() {
        assert_eq!(normalized(b"a\r\nb\r\n".to_vec()), b"a\nb\n");
        assert_eq!(normalized(b"\0\r\n".to_vec()), b"\0\r\n");
    }

    fn rig_doc() -> Value {
        json!({ "mode": "chassis-rig", "pass": true, "metrics": [
            { "name": "validation.mass", "value": 500.0, "unit": "kg", "target": { "min": 500.0, "max": 510.0, "basis": "reg", "source": "S1" } },
            { "name": "skidpad.lateral", "value": 0.5057842494136535, "unit": "g" },
            { "name": "braking_30.first_lock", "value": null, "unit": "ms" }
        ] })
    }

    #[test]
    fn the_reference_round_trips() {
        let (spec, root) = ff1600();
        let m = flatten("chassis", &rig_doc());
        let inputs = BTreeMap::from([("data/cars/x.toml".to_string(), "ab".to_string())]);
        let text = reference_text(&spec, &root, &m, &inputs, "abc1234", "2026-11-17");
        let r: Reference = toml::from_str(&text).unwrap();
        assert_eq!(r.metrics, m);
        assert_eq!(r.inputs, inputs);
        assert_eq!(r.conditions, conditions(&spec));
        assert_eq!((r.car, r.track, r.version), (spec.car.clone(), spec.track.clone(), spec.version.clone()));
        assert_eq!(r.metrics["chassis.validation.mass"].basis.as_deref(), Some("reg"));
        assert_eq!(r.metrics["chassis.braking_30.first_lock"].value, None);
    }

    #[test]
    fn judging_a_case() {
        let (spec, root) = ff1600();
        let then = flatten("chassis", &rig_doc());
        let reference = Reference {
            version: spec.version.clone(),
            car: spec.car.clone(),
            track: spec.track.clone(),
            saved: "-".into(),
            commit: "-".into(),
            conditions: conditions(&spec),
            cases: case_commands(&spec, &root),
            inputs: BTreeMap::new(),
            metrics: then.clone(),
        };
        let run_of = |metrics: BTreeMap<String, Entry>| Run { metrics, cases: BTreeMap::from([("chassis".into(), CaseRun { ok: true, ..CaseRun::default() })]) };
        let approved = Approved::default();
        let same = judge_case("chassis", &run_of(then.clone()), Some(&reference), &approved, false, &spec);
        assert_eq!(same.status, Status::Pass, "{:?}", same.review);

        let mut moved = then.clone();
        moved.get_mut("chassis.skidpad.lateral").unwrap().value = Some(0.51);
        moved.insert("chassis.new.metric".into(), Entry { value: Some(1.0), unit: "-".into(), case: "chassis".into(), min: None, max: None, basis: None, source: None });
        let c = judge_case("chassis", &run_of(moved.clone()), Some(&reference), &approved, false, &spec);
        assert_eq!(c.status, Status::NeedsReview);
        assert_eq!(c.review.len(), 2, "{:?}", c.review);
        let loose = judge_case("chassis", &run_of(moved), Some(&reference), &approved, true, &spec);
        assert_eq!(loose.review.len(), 1, "only the new metric asks for review: {:?}", loose.review);
        assert_eq!(loose.details["moved_values"].as_array().map(Vec::len), Some(1));

        let mut heavy = then.clone();
        heavy.get_mut("chassis.validation.mass").unwrap().value = Some(520.0);
        assert_eq!(judge_case("chassis", &run_of(heavy), Some(&reference), &approved, false, &spec).status, Status::Fail);

        let mut short = then;
        short.remove("chassis.skidpad.lateral");
        let c = judge_case("chassis", &run_of(short), Some(&reference), &approved, false, &spec);
        assert_eq!(c.status, Status::Fail);
        assert!(c.failure.unwrap().contains("chassis.skidpad.lateral"));
    }

    #[test]
    fn manoeuvre_metrics_keep_their_names_and_bands() {
        let doc = json!({ "mode": "chassis-rig", "pass": true, "metrics": [
            { "name": "manoeuvres.step.yaw_overshoot", "value": 1.08, "unit": "-", "target": { "min": 1.0, "max": 1.3, "basis": "est", "source": "a well-damped yaw mode" } },
            { "name": "manoeuvres.freq.yaw_phase_1hz", "value": 9.9, "unit": "deg" }
        ] });
        let m = flatten("manoeuvres", &doc);
        let e = &m["manoeuvres.step.yaw_overshoot"];
        assert_eq!((e.min, e.max, e.basis.as_deref(), e.case.as_str()), (Some(1.0), Some(1.3), Some("est"), "manoeuvres"));
        assert!(!m["manoeuvres.freq.yaw_phase_1hz"].banded());
    }

    #[test]
    fn scenario_metrics_keep_their_bands() {
        let doc = json!({ "checks": [ { "id": "scenario.ff1600_launch.seed-1", "metrics": [
            { "name": "0-100 km/h", "value": 5.126, "unit": "s", "threshold": { "min": 4.8, "max": 6.5, "source": { "kind": "published", "reference": "data/scenarios/ff1600_launch.toml", "note": "S5, S6" } } },
            { "name": "simulated", "value": 6.6, "unit": "s" }
        ] } ] });
        let m = flatten("scenarios", &doc);
        let e = &m["scenarios.ff1600_launch.0_100_km_h"];
        assert_eq!((e.min, e.max, e.basis.as_deref()), (Some(4.8), Some(6.5), Some("pub")));
        assert_eq!(e.source.as_deref(), Some("data/scenarios/ff1600_launch.toml: S5, S6"));
        assert!(m["scenarios.ff1600_launch.simulated"].min.is_none());
    }
}
