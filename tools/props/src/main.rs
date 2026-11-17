//! `props`: property and metamorphic tests of the car's physics (APE-334;
//! the library is `apex_props`). Headless, no devices.
//!
//!   props list                         the properties and their assumptions
//!   props run [NAME[,NAME..]|all]      seeded random cases of each (all)
//!       --cases N      cases per property (default 40)
//!       --seed S       the first case's seed (default 1): cases S..S+N
//!       --jobs N       worker threads (default: every core)
//!       --inject K@N   a fault at step N of every case (nan, spin, sink,
//!                      skew), to see the checks catch it
//!       --no-shrink    report failing cases as drawn
//!       --out DIR      where failing cases go (default out/props)
//!   props run --case FILE              one case file again (a failure's)
//!   props kept                         the kept cases, data/props/cases
//!
//! A failing case is shrunk to a minimal one and written to
//! `<out>/<property>/<seed>.toml` with the step, time and state where it
//! failed and the command that reruns it; `<out>/result.json` holds the
//! campaign in the shared verification schema (docs/VERIFICATION.md),
//! also bundled in out/evidence/props-<id>. Exit 0 when every case holds,
//! 1 when one fails, 2 on a usage error.

use apex_evidence::{Artifact, Assertion, Check, Metric, Provenance, Report, Source, SourceKind, Threshold, shell_join};
use apex_props::{CaseFile, Failure, Inject, Lab, PROPERTIES, Property, check, find, generate, kept, shrink};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;
use std::time::Instant;

/// Cases tried while shrinking one failure, at most.
const SHRINK_BUDGET: usize = 400;

#[derive(Debug, Clone)]
struct Options {
    props: Vec<&'static Property>,
    cases: u64,
    seed: u64,
    jobs: usize,
    inject: Option<Inject>,
    shrink: bool,
    out: PathBuf,
    case: Option<PathBuf>,
    kept: bool,
}

fn usage() -> &'static str {
    "usage: props list | props run [NAME[,NAME..]|all] [--cases N] [--seed S] [--jobs N] [--inject KIND@STEP] [--no-shrink] [--out DIR] | props run --case FILE | props kept"
}

fn parse(args: &[String]) -> Result<Option<Options>, String> {
    let mut o = Options { props: PROPERTIES.iter().collect(), cases: 40, seed: 1, jobs: std::thread::available_parallelism().map_or(4, |n| n.get()), inject: None, shrink: true, out: PathBuf::from("out/props"), case: None, kept: false };
    let mut it = args.iter();
    match it.next().map(String::as_str) {
        Some("list") => {
            for p in &PROPERTIES {
                println!("{}: {}\n    assumes: {}\n    tolerance: {} {}", p.name, p.about, p.assumes, p.tolerance, p.unit);
            }
            return Ok(None);
        }
        Some("kept") => {
            o.kept = true;
            return Ok(Some(o));
        }
        Some("run") => {}
        _ => return Err(usage().into()),
    }
    let mut named = false;
    while let Some(a) = it.next() {
        let mut value = |what: &str| it.next().cloned().ok_or(format!("{a} needs {what}"));
        let num = |v: String, what: &str| v.parse::<u64>().map_err(|_| format!("{a} {v:?}: expected {what}"));
        match a.as_str() {
            "--cases" => o.cases = num(value("a number")?, "a number of cases")?.max(1),
            "--seed" => o.seed = num(value("a seed")?, "a seed")?,
            "--jobs" => o.jobs = num(value("a number")?, "a number of threads")?.max(1) as usize,
            "--inject" => o.inject = Some(Inject::parse(&value("KIND@STEP")?)?),
            "--no-shrink" => o.shrink = false,
            "--out" => o.out = PathBuf::from(value("a directory")?),
            "--case" => o.case = Some(PathBuf::from(value("a case file")?)),
            x if x.starts_with('-') => return Err(format!("unknown option {x:?}\n{}", usage())),
            x if !named => {
                named = true;
                if x != "all" {
                    o.props = x.split(',').map(|n| find(n.trim()).ok_or(format!("no property {n:?} (`props list`)"))).collect::<Result<_, _>>()?;
                }
            }
            x => return Err(format!("unexpected {x:?}: give properties as one list, NAME,NAME")),
        }
    }
    Ok(Some(o))
}

/// One case's outcome.
#[derive(Debug, Clone)]
struct Outcome {
    seed: u64,
    result: Result<Option<f64>, Failure>,
    /// For a failure: the shrunk case file written, and its failure.
    written: Option<(PathBuf, Failure, usize)>,
}

fn cargo_props(args: &[String]) -> String {
    let mut all: Vec<String> = ["cargo", "run", "--release", "-p", "apex-props", "--", "run"].iter().map(|s| s.to_string()).collect();
    all.extend(args.iter().cloned());
    shell_join(&all)
}

/// The rerun command for `p` over these seeds.
fn rerun(p: &Property, o: &Options, seed: u64, cases: u64) -> String {
    let mut a = vec![p.name.to_string(), "--seed".into(), seed.to_string(), "--cases".into(), cases.to_string()];
    if let Some(i) = o.inject {
        a.extend(["--inject".into(), format!("{}@{}", i.fault.word(), i.step)]);
    }
    cargo_props(&a)
}

/// Shrink a failure and write its case file; the path, the shrunk case's
/// failure and the cases tried.
fn keep_failure(lab: &Lab, p: &Property, o: &Options, case: &apex_props::Case, f: &Failure) -> (PathBuf, Failure, usize) {
    let (small, sf, tried) = if o.shrink { shrink(lab, p, case, f, SHRINK_BUDGET) } else { (case.clone(), f.clone(), 0) };
    let path = o.out.join(p.name).join(format!("{}.toml", case.seed));
    let note = format!("seed {} of `props run {}`{}, shrunk in {tried} tries from {:.2} s and {} segments", case.seed, p.name, o.inject.map_or(String::new(), |i| format!(" --inject {}@{}", i.fault.word(), i.step)), case.duration(), case.segments.len());
    let file = CaseFile { property: p.name.to_string(), note, case: small };
    let text = file.text(p, Some(&sf), &cargo_props(&["--case".into(), apex_evidence::slash(&path)]));
    if let Some(d) = path.parent() {
        let _ = std::fs::create_dir_all(d);
    }
    let _ = std::fs::write(&path, text);
    (path, sf, tried)
}

/// Run cases `seeds` of `p` on `jobs` threads.
fn campaign(lab: &Lab, p: &'static Property, o: &Options) -> Vec<Outcome> {
    let seeds: Vec<u64> = (o.seed..o.seed + o.cases).collect();
    let next = AtomicUsize::new(0);
    let results: Mutex<Vec<Outcome>> = Mutex::new(Vec::new());
    std::thread::scope(|s| {
        for _ in 0..o.jobs.min(seeds.len()) {
            s.spawn(|| {
                loop {
                    let i = next.fetch_add(1, Ordering::Relaxed);
                    let Some(&seed) = seeds.get(i) else { break };
                    let mut case = generate(p, seed);
                    case.inject = o.inject;
                    let result = check(lab, p, &case);
                    let written = result.as_ref().err().map(|f| keep_failure(lab, p, o, &case, f));
                    if let Ok(mut r) = results.lock() {
                        r.push(Outcome { seed, result, written });
                    }
                }
            });
        }
    });
    let mut r = results.into_inner().unwrap_or_default();
    r.sort_by_key(|x| x.seed);
    r
}

/// A property's campaign as a check in the shared schema.
fn schema_check(p: &Property, o: &Options, runs: &[Outcome], seconds: f64) -> Check {
    let mut c = Check::new(format!("props.{}", p.name));
    let failed: Vec<&Outcome> = runs.iter().filter(|r| r.result.is_err()).collect();
    let worst = runs.iter().filter_map(|r| r.result.as_ref().ok().copied().flatten()).fold(0.0, f64::max);
    let outside = runs.iter().filter(|r| matches!(r.result, Ok(None))).count();
    let source = |what: &str| Source::new(SourceKind::Policy, format!("tools/props/src/lib.rs#{}", p.name)).note(what.to_string());
    c.seconds = Some((seconds * 100.0).round() / 100.0);
    c.seed = Some(o.seed);
    c.inputs = serde_json::json!({ "car": apex_props::CAR, "ground": "flat", "seeds": [o.seed, o.seed + o.cases - 1], "cases": o.cases, "assumes": p.assumes, "inject": o.inject.map(|i| format!("{}@{}", i.fault.word(), i.step)) });
    c.metrics = vec![Metric::info("cases", Some(runs.len() as f64), "count"), Metric::info("outside the assumptions", Some(outside as f64), "count"), Metric::judged("failed", Some(failed.len() as f64), "count", Threshold::at_most(0.0, source("every case holds")))];
    if p.tolerance > 0.0 {
        c.metrics.push(Metric::judged("worst error", Some(worst), p.unit, Threshold::at_most(p.tolerance, source("the property's tolerance"))));
    }
    c.assertions = failed
        .iter()
        .map(|r| {
            let f = r.written.as_ref().map(|w| &w.1).or(r.result.as_ref().err());
            Assertion { name: format!("seed {}", r.seed), pass: false, detail: f.map_or(String::new(), |f| format!("{f}{}", f.state.as_deref().map_or(String::new(), |s| format!("; state: {s}")))) }
        })
        .collect();
    c.evidence = failed.iter().filter_map(|r| r.written.as_ref()).map(|w| Artifact::new("case", &w.0)).collect();
    c.summary = if failed.is_empty() {
        format!("{} cases hold{}{}", runs.len() - outside, if outside > 0 { format!(" ({outside} outside the assumptions)") } else { String::new() }, if p.tolerance > 0.0 { format!("; worst {worst:.3e} {} (tolerance {:.1e})", p.unit, p.tolerance) } else { String::new() })
    } else {
        format!("{} of {} cases fail", failed.len(), runs.len())
    };
    c.failure = (!failed.is_empty()).then(|| failed.iter().take(5).map(|r| format!("seed {}: {}", r.seed, r.written.as_ref().map_or_else(|| r.result.as_ref().err().map(|f| f.to_string()).unwrap_or_default(), |w| format!("{} (minimal case: {})", w.1, apex_evidence::slash(&w.0))))).collect::<Vec<_>>().join("\n"));
    c.rerun = Some(match failed.first().and_then(|r| r.written.as_ref()) {
        Some(w) => cargo_props(&["--case".into(), apex_evidence::slash(&w.0)]),
        None => rerun(p, o, o.seed, o.cases),
    });
    c.settle(!failed.is_empty());
    c
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let o = match parse(&args) {
        Ok(Some(o)) => o,
        Ok(None) => return ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("{e}");
            return ExitCode::from(2);
        }
    };
    let data = Path::new("data");
    let lab = match Lab::load(data) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("props: {e}");
            return ExitCode::from(2);
        }
    };
    // One case file, or the kept ones.
    let files: Vec<(String, CaseFile)> = if let Some(path) = &o.case {
        match std::fs::read_to_string(path).map_err(|e| e.to_string()).and_then(|t| CaseFile::parse(&t)) {
            Ok(f) => vec![(apex_evidence::slash(path), f)],
            Err(e) => {
                eprintln!("{}: {e}", path.display());
                return ExitCode::from(2);
            }
        }
    } else if o.kept {
        match kept(data) {
            Ok(k) => k,
            Err(e) => {
                eprintln!("{e}");
                return ExitCode::from(2);
            }
        }
    } else {
        Vec::new()
    };
    if o.case.is_some() || o.kept {
        let mut bad = 0;
        for (path, f) in &files {
            let p = find(&f.property).expect("checked when read");
            match check(&lab, p, &f.case) {
                Ok(None) => println!("n/a   {path}: outside the assumptions of {} ({})", p.name, p.assumes),
                Ok(Some(e)) => println!("pass  {path}: {} holds{}", p.name, if p.tolerance > 0.0 { format!(" ({e:.3e} {}, tolerance {:.1e})", p.unit, p.tolerance) } else { String::new() }),
                Err(fail) => {
                    bad += 1;
                    println!("FAIL  {path}: {fail}");
                    if let Some(s) = &fail.state {
                        println!("      state: {s}");
                    }
                }
            }
        }
        if files.is_empty() {
            println!("no kept cases (data/{})", apex_props::KEPT);
        }
        return if bad == 0 { ExitCode::SUCCESS } else { ExitCode::FAILURE };
    }
    let started = Instant::now();
    let started_utc = apex_evidence::utc_now();
    let mut checks = Vec::new();
    println!("{:<15} {:>6} {:>6} {:>5}  {:>10} {:>10}  {:>7}", "property", "cases", "failed", "n/a", "worst", "tolerance", "wall s");
    for &p in &o.props {
        let t = Instant::now();
        let runs = campaign(&lab, p, &o);
        let secs = t.elapsed().as_secs_f64();
        let failed = runs.iter().filter(|r| r.result.is_err()).count();
        let worst = runs.iter().filter_map(|r| r.result.as_ref().ok().copied().flatten()).fold(0.0, f64::max);
        let outside = runs.iter().filter(|r| matches!(r.result, Ok(None))).count();
        let tol = if p.tolerance > 0.0 { format!("{:.1e} {}", p.tolerance, p.unit) } else { "-".into() };
        let w = if p.tolerance > 0.0 { format!("{worst:.2e}") } else { "-".into() };
        println!("{:<15} {:>6} {:>6} {:>5}  {:>10} {:>10}  {:>7.1}", p.name, runs.len(), failed, outside, w, tol, secs);
        for r in runs.iter().filter(|r| r.result.is_err()) {
            if let Some((path, f, tried)) = &r.written {
                println!("  FAIL seed {}: {f}\n       minimal case ({tried} tries): {}", r.seed, apex_evidence::slash(path));
                if let Some(s) = &f.state {
                    println!("       state: {s}");
                }
            }
        }
        checks.push(schema_check(p, &o, &runs, secs));
    }
    let config = serde_json::json!({ "properties": o.props.iter().map(|p| p.name).collect::<Vec<_>>(), "cases": o.cases, "seed": o.seed, "jobs": o.jobs, "inject": o.inject.map(|i| format!("{}@{}", i.fault.word(), i.step)), "shrink": o.shrink });
    let mut cmd = vec![o.props.iter().map(|p| p.name).collect::<Vec<_>>().join(","), "--cases".into(), o.cases.to_string(), "--seed".into(), o.seed.to_string()];
    if let Some(i) = o.inject {
        cmd.extend(["--inject".into(), format!("{}@{}", i.fault.word(), i.step)]);
    }
    let mut report = Report::new("props", cargo_props(&cmd), started_utc, (started.elapsed().as_secs_f64() * 10.0).round() / 10.0, config, Provenance::collect("main"), checks);
    let _ = std::fs::create_dir_all(&o.out);
    match apex_evidence::bundle::write(&mut report, Path::new("."), Path::new("out/evidence"), "props", apex_evidence::bundle::keep()) {
        Ok((_, dir)) => println!("evidence: {}", apex_evidence::slash(&dir)),
        Err(e) => eprintln!("evidence: not bundled: {e}"),
    }
    let result = o.out.join("result.json");
    let _ = std::fs::write(&result, report.to_json());
    println!("{}: {} (`cargo xtask report {}`)", report.status.word(), apex_evidence::slash(&result), apex_evidence::slash(&o.out));
    if report.checks.iter().all(|c| c.status == apex_evidence::Status::Pass) { ExitCode::SUCCESS } else { ExitCode::FAILURE }
}
