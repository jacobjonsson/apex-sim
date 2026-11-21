//! Project tasks, run as `cargo xtask TASK` (the alias is in
//! .cargo/config.toml).
//!
//! `cargo xtask verify [--quick] [--perf] [--long] [--save-baseline] [--only
//! STEP[,STEP]] [--track ID] [--repeats N]` checks a change in one
//! command, in order, each step logged to `out/verify/<step>.log`:
//!
//! - `clippy`: `cargo clippy --workspace --all-targets -- -D warnings`
//! - `test`: `cargo xtask test` (`cargo test --workspace` with the test
//!   binaries side by side, run_tests.rs)
//! - `build`: `cargo build --release -p apex-drive` (for the steps below)
//! - `lap`: `drive lap 3`: every lap valid, lap 2 in the track's
//!   `robot_lap` window
//! - `preview`: `drive preview 10 --shots out/verify/shots`: renders, the
//!   GPU within its budget
//! - `refs`, always, last: the governed baselines and thresholds
//!   (data/verify/references.toml) against their approved versions on
//!   `main`; any change needs review (refs.rs, APE-332)
//! - with `--perf`, `bench`: `drive bench 8 --skies june` (the three
//!   quality presets on triple screens), and `perf`: `drive preview 12`
//!   three times (`--repeats`), the medians of its FFB, physics, render
//!   and audio timings; then the gate compares them with this machine's
//!   baseline in data/perf/baseline.toml (see perf.rs)
//! - with `--long`, `long`: `drive scenario long` (APE-335), the long-run
//!   suite (many laps, rests, resets, barrier strikes, wet and dry; the
//!   car's invariants every step, each run done twice and compared): a
//!   few minutes; each run's check joins the report
//!
//! `--quick` (under a minute when the release build is warm, about two
//! after a change to drive): clippy, `drive lap 1` and `drive preview 5`;
//! no tests (the workspace's take about 45 s, more on a busy machine,
//! and which crates a change touches says little: run the full verify
//! before committing). `--only` runs just the steps
//! named (any of the above, `bench` and `perf` too). `--save-baseline`
//! (with the perf steps) stores this run's numbers as the machine's
//! baseline. `--track ID` drives the lap, preview, bench and perf steps
//! there.
//!
//! Writes `out/verify/summary.json`, a report in the shared verification
//! schema (apex-evidence, APE-330): the overall status (pass, fail or
//! needs_review), the provenance (commit, branch, uncommitted files,
//! machine, compiler), and a check per step (and per failing test) with
//! its metrics (units, thresholds and where each threshold comes from),
//! evidence (logs, summaries, shots), failure excerpt and the command
//! that reruns it. Each run is also bundled (APE-331) in
//! `out/evidence/<id>/`: the manifest, copies of the logs, summaries,
//! shots and replays with their SHA-256, and the uncommitted changes,
//! enough to rebuild the tree and rerun every failed check
//! (apex_evidence::bundle). `cargo xtask report` reads either. Prints a table and
//! exits 0 on pass, 1 on a failure, 3 when something needs review.
//! Never runs `drive` itself, `drive menu`, `calibrate` or `ffb-spike`:
//! only the modes that touch no device.
//!
//! `cargo xtask ab BASE_REF [RUN ...]` runs the same commands on a base
//! commit (built once in a shared cache) and on the working tree and
//! prints before -> after tables, also as Markdown for a closing comment
//! (ab/mod.rs; `cargo xtask ab --help`).

mod ab;
mod dxc;
mod envelope;
mod perf;
mod refs;
mod run_tests;
mod sensitivity;

use apex_evidence::{Artifact, Assertion, Check, Metric, Provenance, Report, Source, SourceKind, Status, Threshold, shell_join};
use serde_json::{Value, json};
use std::fs::{self, File};
use std::io::{BufRead, BufReader};
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, Stdio};
use std::time::Instant;

const OUT: &str = "out/verify";
/// Where the evidence bundles go (one directory per run).
const EVIDENCE: &str = "out/evidence";

const USAGE: &str = "usage: cargo xtask verify [--quick] [--perf] [--long] [--envelope] [--save-baseline] [--only STEP[,STEP]] [--track ID] [--repeats N]

  steps: clippy, test, build, lap, preview; with --perf also bench, perf;
         with --long the long-run scenarios; with --envelope the FF1600's
         reference envelope (`cargo xtask envelope`); always refs last
         (baselines and thresholds changed against main)
  --quick           clippy, lap 1, preview 5 (no tests)
  --perf            also the bench and the perf preview, gated against
                    this machine's baseline (data/perf/baseline.toml)
  --save-baseline   write this run's perf numbers as the machine's baseline
                    (working tree: needs review until approved on main)
  --envelope        also the FF1600 reference envelope: the rigs, laps and
                    scenarios against data/reference/ff1600_v1.toml (~2 min)
  --only STEPS      just these steps (comma list)
  --track ID        lap, preview, bench and perf on this track
  --repeats N       perf previews for the medians (default 3)

Results: out/verify/summary.json (apex-evidence schema), logs
out/verify/<step>.log, and the run's evidence bundle out/evidence/<id>
(manifest.json, every file the checks name, the uncommitted changes).
Exit 0 pass, 1 fail, 3 needs review.

       cargo xtask test [-p PKG]... [--jobs N] [--no-doc] [-- TEST_ARGS]
  the workspace's tests, the test binaries side by side (about half the
  time of `cargo test --workspace`; `cargo xtask test --help`).

       cargo xtask report [PATH]
  read a result (summary.json, result.json, a bundle directory) and print
  its checks, why each non-passing one failed and how to rerun it.

       cargo xtask ab BASE_REF [RUN ...] [--repeats N] [--profile P] [-- ARGS]
  before -> after: the same runs on BASE_REF and the working tree
  (`cargo xtask ab --help`).

       cargo xtask envelope [--twice] [--save] [--only CASE[,CASE]]
  the FF1600's frozen validation cases against its reference envelope
  (`cargo xtask envelope --help`).

       cargo xtask sensitivity [--step F] [--cases CASE[,CASE]] [--kinds KIND[,KIND]] [--only TEXT[,TEXT]]
  ranks the FF1600's parameters by how much each moves its lap time and
  validation targets (`cargo xtask sensitivity --help`).

       cargo xtask dxc [fetch [--dry-run] [--force] [--yes]]
  the pinned DirectX Shader Compiler apex-render builds its shaders with:
  where it is looked for, and its download (`cargo xtask dxc --help`).";

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("verify") => match Options::parse(&args[1..]) {
            Ok(o) => verify(&o),
            Err(e) => {
                eprintln!("xtask verify: {e}\n\n{USAGE}");
                ExitCode::from(2)
            }
        },
        Some("test") => run_tests::main(&args[1..]),
        Some("ab") => ab::main(&args[1..]),
        Some("envelope") => envelope::main(&args[1..]),
        Some("sensitivity") => sensitivity::main(&args[1..]),
        Some("dxc") => dxc::main(&args[1..]),
        Some("report") => report(&args[1..]),
        Some("--help" | "-h" | "help") => {
            println!("{USAGE}");
            ExitCode::SUCCESS
        }
        _ => {
            eprintln!("{USAGE}");
            ExitCode::from(2)
        }
    }
}

/// `verify`'s command line.
#[derive(Debug, Default)]
struct Options {
    /// The arguments as given (for the rerun command).
    args: Vec<String>,
    quick: bool,
    perf: bool,
    long: bool,
    envelope: bool,
    save_baseline: bool,
    only: Option<Vec<String>>,
    track: Option<String>,
    repeats: usize,
}

const STEPS: [&str; 9] = ["clippy", "test", "build", "lap", "preview", "bench", "perf", "long", "envelope"];

impl Options {
    fn parse(args: &[String]) -> Result<Self, String> {
        let mut o = Self { args: args.to_vec(), repeats: 3, ..Self::default() };
        let mut it = args.iter();
        while let Some(a) = it.next() {
            let mut value = |what: &str| it.next().filter(|v| !v.starts_with("--")).cloned().ok_or(format!("{a} needs {what}"));
            match a.as_str() {
                "--quick" => o.quick = true,
                "--perf" => o.perf = true,
                "--long" => o.long = true,
                "--envelope" => o.envelope = true,
                "--save-baseline" => o.save_baseline = true,
                "--only" => {
                    let steps: Vec<String> = value("a list of steps")?.split(',').map(|s| s.trim().to_string()).collect();
                    if let Some(bad) = steps.iter().find(|s| !STEPS.contains(&s.as_str()) && *s != "refs") {
                        return Err(format!("--only: no step {bad:?} (steps: {}, refs)", STEPS.join(", ")));
                    }
                    o.only = Some(steps);
                }
                "--track" => o.track = Some(value("a track id")?),
                "--repeats" => o.repeats = value("a count")?.parse().ok().filter(|&n| n >= 1).ok_or("--repeats: expected 1 or more")?,
                other => return Err(format!("unknown option {other:?}")),
            }
        }
        if o.quick && o.perf {
            return Err("--quick or --perf, not both".into());
        }
        if o.save_baseline && !o.perf && !o.only.as_ref().is_some_and(|s| s.iter().any(|s| s == "bench" || s == "perf")) {
            return Err("--save-baseline needs the perf steps (--perf, or --only bench,perf)".into());
        }
        Ok(o)
    }

    /// The steps to run, in order.
    fn steps(&self) -> Vec<&'static str> {
        let wanted = |s: &str| match &self.only {
            Some(only) => only.iter().any(|o| o == s),
            None if s == "envelope" => self.envelope,
            None if self.quick => !matches!(s, "test" | "bench" | "perf" | "long") || (s == "long" && self.long),
            None if s == "long" => self.long,
            None => !matches!(s, "bench" | "perf") || self.perf,
        };
        let mut steps: Vec<&'static str> = STEPS.into_iter().filter(|s| wanted(s)).collect();
        // The drive steps need the release build.
        if steps.iter().any(|s| DRIVE_STEPS.contains(s)) && !steps.contains(&"build") {
            let at = steps.iter().position(|s| DRIVE_STEPS.contains(s)).unwrap_or(0);
            steps.insert(at, "build");
        }
        steps
    }
}

const DRIVE_STEPS: [&str; 5] = ["lap", "preview", "bench", "perf", "long"];

/// What a step did.
#[derive(Debug, Default)]
struct Outcome {
    name: &'static str,
    pass: bool,
    seconds: f64,
    /// The step's key numbers.
    numbers: Value,
    /// One line of them for the table.
    line: String,
    log: String,
    failure: Option<String>,
    /// Its numbers with units and thresholds.
    metrics: Vec<Metric>,
    assertions: Vec<Assertion>,
    /// Files that show it, besides the log.
    evidence: Vec<Artifact>,
    /// Why it needs review (a reference missing or changed).
    review: Vec<String>,
    /// The command that reruns just it.
    rerun: Option<String>,
    /// What decides it besides the code (track, laps, seconds).
    inputs: Value,
    /// Further checks it found (one per failing test).
    extra: Vec<Check>,
}

impl Outcome {
    /// The step as checks in the shared schema: its own, then the extras.
    fn checks(&self) -> Vec<Check> {
        let mut c = Check::new(format!("verify.{}", self.name));
        c.summary = self.line.clone();
        c.seconds = Some(round(self.seconds, 1));
        c.inputs = self.inputs.clone();
        c.metrics = self.metrics.clone();
        c.assertions = self.assertions.clone();
        c.evidence = std::iter::once(Artifact::new("log", &self.log)).chain(self.evidence.iter().cloned()).collect();
        c.failure = self.failure.clone();
        c.review = self.review.clone();
        c.rerun = self.rerun.clone();
        c.details = self.numbers.clone();
        c.settle(!self.pass);
        std::iter::once(c).chain(self.extra.iter().cloned()).collect()
    }
}

/// The workspace root (this crate is tools/xtask). Not canonicalized:
/// on Windows that gives a `\\?\` path, and cargo run from there sees
/// another workspace path and rebuilds everything.
fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).ancestors().nth(2).map_or_else(|| PathBuf::from("."), Path::to_path_buf)
}

fn verify(o: &Options) -> ExitCode {
    let root = root();
    if let Err(e) = std::env::set_current_dir(&root) {
        eprintln!("xtask verify: cannot enter {}: {e}", root.display());
        return ExitCode::FAILURE;
    }
    if let Err(e) = fs::create_dir_all(OUT) {
        eprintln!("xtask verify: cannot create {OUT}: {e}");
        return ExitCode::FAILURE;
    }
    let started = Instant::now();
    let started_utc = apex_evidence::utc_now();
    let provenance = Provenance::collect("main");
    let approved = refs::Approved::of(provenance.reference_commit.as_deref());
    let steps = o.steps();
    println!("verify: {}{}", steps.join(", "), if o.quick { " (quick)" } else { "" });
    let mut outcomes: Vec<Outcome> = Vec::new();
    let mut drive_exe: Option<PathBuf> = None;
    let mut perf_runs = perf::Runs::default();
    for &name in &steps {
        print!("  {name:<8} ... ");
        use std::io::Write;
        let _ = std::io::stdout().flush();
        let t0 = Instant::now();
        let log = format!("{OUT}/{name}.log");
        let mut out = match name {
            "clippy" => clippy(&log),
            "test" => test(&log),
            "build" => {
                let (outcome, exe) = build(&log);
                drive_exe = exe;
                outcome
            }
            "envelope" => envelope_step(&log),
            step => match &drive_exe {
                Some(exe) => drive_step(step, exe, &log, o, &mut perf_runs, &approved),
                None => Outcome::failed(name, &log, "not run: the release build of apex-drive failed"),
            },
        };
        out.seconds = t0.elapsed().as_secs_f64();
        println!("{} in {:.0} s  {}", step_status(&out).word(), out.seconds, out.line);
        outcomes.push(out);
    }
    let gate = (!perf_runs.is_empty()).then(|| perf::gate(&perf_runs, o.save_baseline, &approved));
    if let Some(g) = &gate {
        outcomes.push(g.outcome(o));
    }
    // Last, so it sees a baseline this run saved.
    let t0 = Instant::now();
    let mut governed = refs::check(&approved);
    governed.seconds = t0.elapsed().as_secs_f64();
    println!("  {:<8} ... {} in {:.0} s  {}", governed.name, step_status(&governed).word(), governed.seconds, governed.line);
    outcomes.push(governed);
    let checks: Vec<Check> = outcomes.iter().flat_map(Outcome::checks).collect();
    let config = json!({ "quick": o.quick, "perf": o.perf, "only": o.only, "track": o.track, "save_baseline": o.save_baseline, "repeats": o.repeats, "steps": steps, "perf_gate": gate.as_ref().map(perf::Gate::json) });
    let command = shell_join(&["cargo", "xtask", "verify"].into_iter().map(String::from).chain(o.args.iter().cloned()).collect::<Vec<_>>());
    let mut report = Report::new("xtask verify", command, started_utc, round(started.elapsed().as_secs_f64(), 1), config, provenance, checks);
    report.provenance.machine.gpu = outcomes.iter().find_map(|s| s.numbers["adapter"].as_str().map(String::from));
    // The evidence bundle (APE-331): copies of every file the checks
    // name, hashed, with the uncommitted changes; summary.json gets the
    // hashes and the bundle's id.
    let bundle = apex_evidence::bundle::write(&mut report, Path::new("."), Path::new(EVIDENCE), "verify", apex_evidence::bundle::keep());
    let path = format!("{OUT}/summary.json");
    if let Err(e) = fs::write(&path, report.to_json()) {
        eprintln!("xtask verify: cannot write {path}: {e}");
    }
    print_table(&outcomes, &report, &path);
    match &bundle {
        Ok((_, dir)) => println!("  evidence   {} (`cargo xtask report latest`)", apex_evidence::slash(dir)),
        Err(e) => println!("  evidence   not bundled: {e}"),
    }
    if let Some(g) = &gate {
        g.print();
    }
    finish(&report)
}

/// The `envelope` step: `cargo xtask envelope` as a child (it builds its
/// own rigs), judged by its result: its failures fail the step, its
/// reviews are the step's.
fn envelope_step(log: &str) -> Outcome {
    let result = "out/envelope/result.json";
    let _ = fs::remove_file(result);
    let exe = std::env::current_exe().unwrap_or_else(|_| PathBuf::from("xtask"));
    run_logged(Command::new(exe).arg("envelope"), log);
    let report = match fs::read_to_string(result).map_err(|e| e.to_string()).and_then(|t| Report::from_json(&t)) {
        Ok(r) => r,
        Err(e) => return Outcome::failed("envelope", log, &format!("no {result}: {e}\n{}", tail(&read_log(log), 20))),
    };
    let not = |s: Status| report.checks.iter().filter(|c| c.status == s).collect::<Vec<_>>();
    let (failed, review) = (not(Status::Fail), not(Status::NeedsReview));
    let metrics: usize = report.checks.iter().filter_map(|c| c.details["metrics"].as_u64()).sum::<u64>() as usize;
    let line = format!(
        "{metrics} metrics, {} checks: {} pass, {} fail, {} need review",
        report.checks.len(),
        report.count(Status::Pass),
        failed.len(),
        review.len()
    );
    let failure = (!failed.is_empty()).then(|| {
        failed.iter().map(|c| format!("{}: {}\n{}", c.id, c.summary, c.failure.as_deref().unwrap_or(""))).collect::<Vec<_>>().join("\n")
    });
    let mut reasons: Vec<String> = review.iter().flat_map(|c| c.review.iter().take(5).map(move |r| format!("{}: {r}", c.id))).collect();
    let total: usize = review.iter().map(|c| c.review.len()).sum();
    if total > reasons.len() {
        reasons.push(format!("... {} more in {result}", total - reasons.len()));
    }
    Outcome {
        name: "envelope",
        pass: failed.is_empty(),
        numbers: json!({ "status": report.status.word(), "checks": report.checks.len() }),
        line,
        log: log.into(),
        failure,
        evidence: vec![Artifact::new("summary", result), Artifact::new("summary", "out/envelope/envelope.md")],
        review: reasons,
        rerun: Some("cargo xtask envelope".into()),
        ..Outcome::default()
    }
}

/// A step's status, as its check has it.
fn step_status(s: &Outcome) -> Status {
    s.checks().first().map_or(Status::Fail, |c| c.status)
}

fn print_table(outcomes: &[Outcome], report: &Report, path: &str) {
    println!("\n  step       result        time  numbers");
    for s in outcomes {
        println!("  {:<10} {:<12} {:>5.0} s  {}", s.name, step_status(s).word(), s.seconds, s.line);
    }
    println!("  {:<10} {:<12} {:>5.0} s  {path}", "total", report.status.word(), report.seconds);
}

/// The verdict line, then each check that did not pass (why, and how to
/// rerun it); the exit code.
fn finish(report: &Report) -> ExitCode {
    let not = |s: Status| report.checks.iter().filter(|c| c.status == s).map(|c| c.id.as_str()).collect::<Vec<_>>();
    let (failed, review) = (not(Status::Fail), not(Status::NeedsReview));
    match report.status {
        Status::Pass => println!("verify: PASS"),
        Status::Fail => println!("verify: FAIL ({}){}", failed.join(", "), if review.is_empty() { String::new() } else { format!("; needs review: {}", review.join(", ")) }),
        Status::NeedsReview => println!("verify: NEEDS REVIEW ({}): not a pass; a person decides", review.join(", ")),
    }
    for c in report.checks.iter().filter(|c| c.status != Status::Pass) {
        println!("\n--- {} {} ---", c.id, c.status.word());
        if let Some(f) = &c.failure {
            println!("{}", f.trim_end());
        }
        for r in &c.review {
            println!("review: {r}");
        }
        if let Some(r) = &c.rerun {
            println!("rerun: {r}");
        }
    }
    ExitCode::from(report.status.exit_code())
}

/// `cargo xtask report [PATH]`: read a result in the shared schema and
/// print it; exits with its status.
fn report(args: &[String]) -> ExitCode {
    let _ = std::env::set_current_dir(root());
    let path = match args.first().map(String::as_str) {
        Some("--help" | "-h") => {
            println!("usage: cargo xtask report [PATH]\n\n  PATH: a result JSON (out/verify/summary.json, out/scenario/result.json),\n  a directory holding one, or an evidence bundle (out/evidence/<id>, checked\n  against its hashes; `latest` for the newest); default out/verify/summary.json.");
            return ExitCode::SUCCESS;
        }
        Some("latest") => match apex_evidence::bundle::latest(Path::new(EVIDENCE)) {
            Some(d) => d,
            None => {
                eprintln!("xtask report: no bundle in {EVIDENCE}");
                return ExitCode::from(2);
            }
        },
        Some(p) => PathBuf::from(p),
        None => PathBuf::from(format!("{OUT}/summary.json")),
    };
    match Report::read(&path) {
        Ok((r, dir)) => {
            print!("{}", r.render());
            // A bundle: check it against its manifest too.
            if dir.join("manifest.json").is_file() {
                match apex_evidence::bundle::check(&dir) {
                    Ok(p) if p.is_empty() => println!("\nbundle {}: intact, every artifact matches its SHA-256", apex_evidence::slash(&dir)),
                    Ok(p) => {
                        println!("\nbundle {}: {} problems", apex_evidence::slash(&dir), p.len());
                        for x in &p {
                            println!("  {x}");
                        }
                    }
                    Err(e) => println!("\nbundle not checked: {e}"),
                }
            }
            ExitCode::from(r.status.exit_code())
        }
        Err(e) => {
            eprintln!("xtask report: {e}");
            ExitCode::from(2)
        }
    }
}

impl Outcome {
    fn failed(name: &'static str, log: &str, why: &str) -> Self {
        Self { name, numbers: json!({}), line: why.to_string(), log: log.to_string(), failure: Some(why.to_string()), ..Self::default() }
    }
}

/// Zero of a count, by policy.
fn none_allowed(name: &str, n: usize, why: &str) -> Metric {
    Metric::judged(name, Some(n as f64), "count", Threshold::at_most(0.0, Source::new(SourceKind::Policy, why)))
}

/// Runs `cmd` with its output (both streams) into `log`; its exit status
/// (false when it could not start, said in the log).
fn run_logged(cmd: &mut Command, log: &str) -> bool {
    let file = match File::create(log) {
        Ok(f) => f,
        Err(e) => {
            eprintln!("xtask verify: cannot create {log}: {e}");
            return false;
        }
    };
    let err = file.try_clone();
    let status = match err {
        Ok(err) => cmd.stdin(Stdio::null()).stdout(file).stderr(err).status(),
        Err(e) => Err(e),
    };
    match status {
        Ok(s) => s.success(),
        Err(e) => {
            let _ = fs::write(log, format!("could not start {cmd:?}: {e}\n"));
            false
        }
    }
}

fn read_log(log: &str) -> Vec<String> {
    File::open(log).map(|f| BufReader::new(f).lines().map_while(Result::ok).collect()).unwrap_or_default()
}

/// The last `n` lines of a log.
fn tail(lines: &[String], n: usize) -> String {
    lines[lines.len().saturating_sub(n)..].join("\n")
}

/// The compiler's diagnostics in a cargo log (each `error`/`warning`
/// with the lines under it, up to `max` lines in all).
fn diagnostics(lines: &[String], max: usize) -> String {
    let mut out = Vec::new();
    let mut inside = false;
    for l in lines {
        let starts = (l.starts_with("error") || l.starts_with("warning")) && !l.starts_with("warning: build failed") && !l.contains("generated") && !l.starts_with("error: could not compile");
        if starts {
            inside = true;
        } else if l.trim().is_empty() || l.starts_with("    Checking") || l.starts_with("   Compiling") {
            inside = false;
        }
        if inside {
            out.push(l.as_str());
            if out.len() >= max {
                break;
            }
        }
    }
    out.join("\n")
}

fn cargo() -> Command {
    Command::new(std::env::var("CARGO").unwrap_or_else(|_| "cargo".into()))
}

const CLIPPY: [&str; 7] = ["cargo", "clippy", "--workspace", "--all-targets", "--", "-D", "warnings"];

fn clippy(log: &str) -> Outcome {
    let ok = run_logged(cargo().args(&CLIPPY[1..]), log);
    let lines = read_log(log);
    let count = |p: &str| lines.iter().filter(|l| l.starts_with(p) && !l.contains("generated") && !l.starts_with("error: could not compile") && !l.starts_with("warning: build failed")).count();
    let (errors, warnings) = (count("error"), count("warning"));
    let failure = (!ok).then(|| {
        let d = diagnostics(&lines, 40);
        if d.is_empty() { tail(&lines, 20) } else { d }
    });
    Outcome {
        name: "clippy",
        pass: ok,
        numbers: json!({ "errors": errors, "warnings": warnings }),
        line: format!("{errors} errors, {warnings} warnings (-D warnings)"),
        log: log.into(),
        failure,
        metrics: vec![none_allowed("errors", errors, "CLAUDE.md#Build and test: clippy -D warnings"), none_allowed("warnings", warnings, "CLAUDE.md#Build and test: clippy -D warnings")],
        rerun: Some(CLIPPY.join(" ")),
        ..Outcome::default()
    }
}

/// The workspace's tests, `cargo xtask test` (this program, the test
/// binaries side by side; its log reads as `cargo test --workspace`'s).
fn test(log: &str) -> Outcome {
    let ok = match std::env::current_exe() {
        Ok(me) => run_logged(Command::new(me).arg("test"), log),
        Err(_) => run_logged(cargo().args(["test", "--workspace"]), log),
    };
    let lines = read_log(log);
    // "test result: ok. 12 passed; 0 failed; 1 ignored; 0 measured; ..."
    let (mut passed, mut failed, mut ignored) = (0u64, 0u64, 0u64);
    for l in lines.iter().filter_map(|l| l.strip_prefix("test result: ")) {
        for part in l.split(';') {
            let mut w = part.split_whitespace().rev();
            let (Some(what), Some(n)) = (w.next(), w.next()) else { continue };
            let n: u64 = n.parse().unwrap_or(0);
            match what {
                "passed" => passed += n,
                "failed" => failed += n,
                "ignored" => ignored += n,
                _ => {}
            }
        }
    }
    let failing: Vec<String> = lines.iter().filter(|l| l.starts_with("test ") && l.ends_with("FAILED")).map(|l| l.trim_start_matches("test ").trim_end_matches(" ... FAILED").to_string()).collect();
    let failure = (!ok).then(|| {
        // The failures' output, else the compiler's errors, else the end.
        let from = lines.iter().position(|l| l.trim() == "failures:");
        match from {
            Some(k) => lines[k..lines.len().min(k + 60)].join("\n"),
            None => {
                let d = diagnostics(&lines, 40);
                if d.is_empty() { tail(&lines, 25) } else { d }
            }
        }
    });
    let extra = failing_tests(&lines, log);
    Outcome {
        name: "test",
        pass: ok,
        numbers: json!({ "passed": passed, "failed": failed, "ignored": ignored, "failing": failing }),
        line: format!("{passed} passed, {failed} failed, {ignored} ignored"),
        log: log.into(),
        failure,
        metrics: vec![Metric::info("passed", Some(passed as f64), "count"), none_allowed("failed", failed as usize, "every test passes"), Metric::info("ignored", Some(ignored as f64), "count")],
        rerun: Some("cargo xtask test".into()),
        extra,
        ..Outcome::default()
    }
}

/// A check per failing test in a `cargo test` log, each with the command
/// that reruns just it: the package from the test binary's name (cargo
/// metadata maps targets to packages).
fn failing_tests(lines: &[String], log: &str) -> Vec<Check> {
    // The test binary running (its target's name, whether doc tests).
    type Target = Option<(String, bool)>;
    let mut target: Target = None;
    // (its binary, the test, its output)
    let mut found: Vec<(Target, String, Option<String>)> = Vec::new();
    for (k, l) in lines.iter().enumerate() {
        let t = l.trim();
        if let Some(rest) = t.strip_prefix("Running ") {
            // "Running unittests src\\lib.rs (target\\debug\\deps\\apex_core-1a2b.exe)"
            let exe = rest.rsplit(['\\', '/']).next().unwrap_or("").trim_end_matches(')');
            let stem = exe.trim_end_matches(".exe");
            let name = stem.rsplit_once('-').map_or(stem, |(n, _)| n);
            target = Some((name.to_string(), false));
        } else if let Some(name) = t.strip_prefix("Doc-tests ") {
            target = Some((name.to_string(), true));
        } else if let Some(name) = l.strip_prefix("test ").and_then(|r| r.strip_suffix(" ... FAILED")) {
            // Its output: the "---- name stdout ----" block.
            let head = format!("---- {name} stdout ----");
            let output = lines[k..].iter().position(|x| x.trim() == head).map(|p| {
                let from = k + p + 1;
                lines[from..].iter().take_while(|x| !x.starts_with("---- ") && x.trim() != "failures:").take(25).cloned().collect::<Vec<_>>().join("\n")
            });
            found.push((target.clone(), name.to_string(), output));
        }
    }
    if found.is_empty() {
        return Vec::new();
    }
    let packages = target_packages();
    found
        .into_iter()
        .map(|(target, name, output)| {
            let package = target.as_ref().and_then(|(t, _)| packages.iter().find(|(n, _)| n.replace('-', "_") == *t).map(|(_, p)| p.clone()));
            let doc = target.as_ref().is_some_and(|t| t.1);
            let mut c = Check::new(format!("test.{}.{name}", package.as_deref().unwrap_or("?")));
            c.summary = format!("{name} failed");
            c.failure = Some(output.unwrap_or_else(|| format!("{name} failed (see {log})")));
            c.evidence = vec![Artifact::new("log", log)];
            c.rerun = Some(match (&package, doc) {
                (Some(p), true) => shell_join(&["cargo", "test", "-p", p, "--doc", "--", &name]),
                (Some(p), false) => shell_join(&["cargo", "test", "-p", p, "--", &name, "--exact"]),
                (None, _) => shell_join(&["cargo", "test", "--workspace", "--", &name, "--exact"]),
            });
            c.settle(true);
            c
        })
        .collect()
}

/// Every target in the workspace and its package (`cargo metadata`).
fn target_packages() -> Vec<(String, String)> {
    let out = cargo().args(["metadata", "--no-deps", "--format-version", "1"]).stdin(Stdio::null()).stderr(Stdio::null()).output();
    let Some(v) = out.ok().and_then(|o| serde_json::from_slice::<Value>(&o.stdout).ok()) else { return Vec::new() };
    let mut all = Vec::new();
    for p in v["packages"].as_array().into_iter().flatten() {
        let package = p["name"].as_str().unwrap_or_default().to_string();
        for t in p["targets"].as_array().into_iter().flatten() {
            if let Some(n) = t["name"].as_str() {
                all.push((n.to_string(), package.clone()));
            }
        }
    }
    all
}

/// `cargo build --release -p apex-drive`, and where the `drive`
/// executable landed (wherever the target directory is).
fn build(log: &str) -> (Outcome, Option<PathBuf>) {
    let out = cargo().args(["build", "--release", "-p", "apex-drive", "--message-format=json-render-diagnostics"]).stdin(Stdio::null()).stderr(Stdio::piped()).output();
    let out = match out {
        Ok(o) => o,
        Err(e) => return (Outcome::failed("build", log, &format!("could not start cargo: {e}")), None),
    };
    let stderr = String::from_utf8_lossy(&out.stderr).to_string();
    let _ = fs::write(log, &stderr);
    let exe = String::from_utf8_lossy(&out.stdout)
        .lines()
        .filter_map(|l| serde_json::from_str::<Value>(l).ok())
        .filter(|m| m["reason"] == "compiler-artifact" && m["target"]["name"] == "drive")
        .find_map(|m| m["executable"].as_str().map(PathBuf::from));
    let lines: Vec<String> = stderr.lines().map(str::to_string).collect();
    let pass = out.status.success() && exe.is_some();
    let failure = (!pass).then(|| {
        let d = diagnostics(&lines, 40);
        if d.is_empty() { tail(&lines, 20) } else { d }
    });
    let line = match &exe {
        Some(e) => e.strip_prefix(std::env::current_dir().unwrap_or_default()).unwrap_or(e).display().to_string(),
        None => "no drive executable".into(),
    };
    (Outcome { name: "build", pass, numbers: json!({ "drive": exe }), line, log: log.into(), failure, rerun: Some("cargo build --release -p apex-drive".into()), ..Outcome::default() }, exe)
}

/// `drive ARGS --summary FILE` (and `--track`) as arguments.
fn drive_args(args: &[&str], summary: &str, o: &Options) -> Vec<String> {
    let mut all: Vec<String> = args.iter().map(|s| s.to_string()).collect();
    all.extend(["--summary".into(), summary.into()]);
    if let Some(t) = &o.track {
        all.extend(["--track".into(), t.clone()]);
    }
    all
}

/// The command that reruns `drive ARGS` from the workspace root.
fn drive_rerun(args: &[&str], summary: &str, o: &Options) -> String {
    let mut all: Vec<String> = ["cargo", "run", "--release", "-p", "apex-drive", "--"].iter().map(|s| s.to_string()).collect();
    all.extend(drive_args(args, summary, o));
    shell_join(&all)
}

/// Runs `drive ARGS --summary FILE` (and `--track`); its summary, or why
/// there is none.
fn run_drive(exe: &Path, args: &[&str], summary: &str, log: &str, o: &Options) -> (bool, Option<Value>) {
    let _ = fs::remove_file(summary);
    let mut cmd = Command::new(exe);
    cmd.args(drive_args(args, summary, o));
    let ok = run_logged(&mut cmd, log);
    let doc = fs::read_to_string(summary).ok().and_then(|s| serde_json::from_str::<Value>(&s).ok());
    (ok, doc)
}

/// A drive summary's files (`files`: replay, CSVs) as evidence, and the
/// summary itself.
fn drive_evidence(doc: Option<&Value>, summary: &str) -> Vec<Artifact> {
    let mut e = vec![Artifact::new("summary", summary)];
    if let Some(files) = doc.and_then(|d| d["files"].as_object()) {
        for (role, p) in files {
            if let Some(p) = p.as_str() {
                e.push(Artifact::new(role, p));
            }
        }
    }
    e
}

/// The venue a drive summary ran at, and `extra`.
fn drive_inputs(doc: Option<&Value>, extra: Value) -> Value {
    let mut v = json!({ "track": doc.map(|d| d["track"].clone()), "car": doc.map(|d| d["car"].clone()) });
    if let (Some(m), Value::Object(e)) = (v.as_object_mut(), extra) {
        m.extend(e);
    }
    v
}

/// The drive summary's failure, else the log's end.
fn drive_failure(doc: Option<&Value>, log: &str) -> String {
    let lines = read_log(log);
    match doc.and_then(|d| d["failure"].as_str()) {
        Some(f) => format!("{f}\n(log: {log})\n{}", tail(&lines, 8)),
        None => tail(&lines, 20),
    }
}

fn drive_step(step: &'static str, exe: &Path, log: &str, o: &Options, runs: &mut perf::Runs, approved: &refs::Approved) -> Outcome {
    match step {
        "lap" => {
            let laps = if o.quick { "1" } else { "3" };
            let summary = format!("{OUT}/lap.json");
            let (ok, doc) = run_drive(exe, &["lap", laps], &summary, log, o);
            let pass = ok && doc.as_ref().is_some_and(|d| d["pass"] == true);
            let numbers = doc.as_ref().map_or(json!({}), lap_numbers);
            let line = lap_line(&numbers);
            let (metrics, review) = lap_metrics(&numbers, approved);
            Outcome {
                name: step,
                pass,
                metrics,
                review,
                assertions: drive_assertions(doc.as_ref()),
                evidence: drive_evidence(doc.as_ref(), &summary),
                rerun: Some(drive_rerun(&["lap", laps], &summary, o)),
                inputs: drive_inputs(doc.as_ref(), json!({ "laps": laps.parse::<u32>().unwrap_or(0) })),
                numbers,
                line,
                log: log.into(),
                failure: (!pass).then(|| drive_failure(doc.as_ref(), log)),
                ..Outcome::default()
            }
        }
        "preview" => {
            let seconds = if o.quick { "5" } else { "10" };
            let summary = format!("{OUT}/preview.json");
            let shots = format!("{OUT}/shots");
            let args = ["preview", seconds, "--shots", &shots, "--volume", "0"];
            let (ok, doc) = run_drive(exe, &args, &summary, log, o);
            let pass = ok && doc.as_ref().is_some_and(|d| d["pass"] == true);
            let numbers = doc.as_ref().map_or(json!({}), |d| {
                let mut n = preview_numbers(&d["preview"]);
                n["shots"] = json!(d["shots"].as_array().map_or(0, Vec::len));
                n["shots_dir"] = json!(shots);
                n
            });
            let line = preview_line(&numbers);
            let mut evidence = drive_evidence(doc.as_ref(), &summary);
            evidence.extend(doc.as_ref().and_then(|d| d["shots"].as_array()).into_iter().flatten().filter_map(Value::as_str).map(|p| Artifact::new("shot", p)));
            Outcome {
                name: step,
                pass,
                metrics: doc.as_ref().map_or_else(Vec::new, |d| render_metrics(&d["preview"])),
                evidence,
                rerun: Some(drive_rerun(&args, &summary, o)),
                inputs: drive_inputs(doc.as_ref(), json!({ "seconds": seconds.parse::<u32>().unwrap_or(0) })),
                numbers,
                line,
                log: log.into(),
                failure: (!pass).then(|| drive_failure(doc.as_ref(), log)),
                ..Outcome::default()
            }
        }
        "bench" => {
            let summary = format!("{OUT}/bench.json");
            let args = ["bench", perf::BENCH_SECONDS, "--skies", "june"];
            let (ok, doc) = run_drive(exe, &args, &summary, log, o);
            let presets: Vec<Value> = doc.as_ref().and_then(|d| d["runs"].as_array()).map_or_else(Vec::new, |r| r.iter().map(preview_numbers).collect());
            // The bench is here for the gate: a run that finished every
            // preset passes, its own GPU budget (triple screens,
            // over on a busy GPU) only reported; the gate judges change.
            let over_budget = doc.as_ref().and_then(|d| d["failure"].as_str()).is_some_and(|f| f.starts_with("GPU over budget"));
            let pass = presets.len() == 3 && (ok || over_budget);
            if let Some(d) = doc.as_ref().filter(|_| pass) {
                runs.bench = Some(d.clone());
            }
            let mut line = presets
                .iter()
                .map(|p| {
                    let budget = if p["budget_pass"] == false { " (over budget)" } else { "" };
                    format!("{} {:.0} fps p99 {:.2} ms{budget}", p["quality"].as_str().unwrap_or("?"), p["fps"].as_f64().unwrap_or(0.0), p["gpu_frame_p99_ms"].as_f64().unwrap_or(0.0))
                })
                .collect::<Vec<_>>()
                .join("; ");
            if over_budget {
                line += "; the budget is reported, not gated";
            }
            // The budget is reported here, not gated: no status on them.
            let metrics = doc.as_ref().and_then(|d| d["runs"].as_array()).into_iter().flatten().flat_map(|r| {
                let q = r["quality"].as_str().unwrap_or("?").to_string();
                render_metrics(r).into_iter().map(move |mut m| {
                    m.name = format!("{q}.{}", m.name);
                    m.status = None;
                    m
                })
            });
            Outcome {
                name: step,
                pass,
                numbers: json!({ "presets": presets }),
                line,
                log: log.into(),
                failure: (!pass).then(|| drive_failure(doc.as_ref(), log)),
                metrics: metrics.collect(),
                evidence: drive_evidence(doc.as_ref(), &summary),
                rerun: Some(drive_rerun(&args, &summary, o)),
                inputs: drive_inputs(doc.as_ref(), json!({ "seconds": perf::BENCH_SECONDS.parse::<u32>().unwrap_or(0), "skies": "june" })),
                ..Outcome::default()
            }
        }
        "perf" => {
            let mut pass = true;
            let mut failure = None;
            let mut each = Vec::new();
            for k in 0..o.repeats {
                let summary = format!("{OUT}/perf-{}.json", k + 1);
                let run_log = format!("{OUT}/perf-{}.log", k + 1);
                let (ok, doc) = run_drive(exe, &["preview", perf::PERF_SECONDS, "--volume", "0"], &summary, &run_log, o);
                // A perf preview over the GPU budget still times the
                // chain; only a run that did not finish fails here.
                let measured = doc.as_ref().is_some_and(|d| d["preview"].is_object());
                if !ok && !measured {
                    pass = false;
                    failure = Some(drive_failure(doc.as_ref(), &run_log));
                }
                if let Some(d) = doc.filter(|_| measured) {
                    each.push(d);
                }
            }
            let _ = fs::write(log, format!("{} perf previews: {OUT}/perf-N.log, summaries {OUT}/perf-N.json\n", o.repeats));
            let numbers: Vec<Value> = each.iter().map(|d| preview_numbers(&d["preview"])).collect();
            let line = match perf::median_line(&numbers) {
                Some(l) => format!("{} runs: {l}", numbers.len()),
                None => "no run measured".into(),
            };
            let evidence = (1..=o.repeats).flat_map(|k| [Artifact::new("summary", format!("{OUT}/perf-{k}.json")), Artifact::new("log", format!("{OUT}/perf-{k}.log"))]).collect();
            let inputs = drive_inputs(each.first(), json!({ "seconds": perf::PERF_SECONDS.parse::<u32>().unwrap_or(0), "repeats": o.repeats }));
            runs.previews = each;
            Outcome {
                name: step,
                pass: pass && !runs.previews.is_empty(),
                numbers: json!({ "runs": numbers }),
                line,
                log: log.into(),
                failure,
                evidence,
                inputs,
                rerun: Some(xtask_rerun(&["perf"], o)),
                ..Outcome::default()
            }
        }
        "long" => long_suite(exe, log),
        _ => Outcome::failed(step, log, "unknown step"),
    }
}

/// The `long` step (APE-335): `drive scenario long`, its result's checks
/// (one per run) joined to the report.
fn long_suite(exe: &Path, log: &str) -> Outcome {
    let dir = format!("{OUT}/long");
    let result = format!("{dir}/result.json");
    let _ = fs::remove_file(&result);
    let mut cmd = Command::new(exe);
    cmd.args(["scenario", "long", "--trace", &dir]);
    let ok = run_logged(&mut cmd, log);
    let rerun = format!("cargo run --release -p apex-drive -- scenario long --trace {dir}");
    let report = fs::read_to_string(&result).ok().and_then(|t| Report::from_json(&t).ok());
    let Some(report) = report else {
        return Outcome { rerun: Some(rerun), ..Outcome::failed("long", log, &format!("no {result}: {}", tail(&read_log(log), 12))) };
    };
    let passed = report.count(Status::Pass);
    let simulated: f64 = report.checks.iter().flat_map(|c| c.metrics.iter()).filter(|m| m.name == "simulated").filter_map(|m| m.value).sum();
    let failing: Vec<String> = report.checks.iter().filter(|c| c.status != Status::Pass).map(|c| format!("{}: {}", c.id, c.failure.as_deref().unwrap_or(&c.summary))).collect();
    Outcome {
        name: "long",
        pass: ok && failing.is_empty() && !report.checks.is_empty(),
        line: format!("{} runs, {passed} passed; {simulated:.0} s simulated, every run twice", report.checks.len()),
        log: log.into(),
        failure: (!failing.is_empty()).then(|| failing.join("\n")),
        numbers: json!({ "runs": report.checks.len(), "passed": passed, "simulated_s": round(simulated, 1), "bundle": report.bundle.as_ref().map(|b| b.id.clone()) }),
        evidence: vec![Artifact::new("summary", &result), Artifact::new("summary", format!("{dir}/summary.txt"))],
        inputs: json!({ "suite": "long" }),
        rerun: Some(rerun),
        extra: report.checks,
        ..Outcome::default()
    }
}

/// `cargo xtask verify --only STEPS` with this run's track and repeats.
fn xtask_rerun(steps: &[&str], o: &Options) -> String {
    let mut a: Vec<String> = ["cargo", "xtask", "verify", "--only"].iter().map(|s| s.to_string()).collect();
    a.push(steps.join(","));
    if let Some(t) = &o.track {
        a.extend(["--track".into(), t.clone()]);
    }
    if o.repeats != 3 && steps.contains(&"perf") {
        a.extend(["--repeats".into(), o.repeats.to_string()]);
    }
    shell_join(&a)
}

/// A drive summary's own checks (`lap`'s laps driven, valid, in window).
fn drive_assertions(doc: Option<&Value>) -> Vec<Assertion> {
    doc.and_then(|d| d["checks"].as_array())
        .into_iter()
        .flatten()
        .map(|c| Assertion { name: c["name"].as_str().unwrap_or("?").into(), pass: c["pass"] == true, detail: c["detail"].as_str().unwrap_or("").into() })
        .collect()
}

/// A lap run's numbers: each lap's time, and lap 2 against the track's
/// robot lap window as approved on main (a regression reference from the
/// robot's own laps; the branch's own window does not count, APE-332);
/// why it needs review (no approved window).
fn lap_metrics(n: &Value, approved: &refs::Approved) -> (Vec<Metric>, Vec<String>) {
    let mut m = Vec::new();
    let mut review = Vec::new();
    let laps = n["laps"].as_array().cloned().unwrap_or_default();
    let track = n["track"].as_str().unwrap_or("?");
    let window = approved.text(LIBRARY).and_then(|t| refs::robot_lap_windows(&t)).and_then(|w| w.get(track).copied());
    if window.is_none() && laps.len() >= 2 {
        review.push(match &approved.commit {
            Some(_) => format!("no approved robot_lap window for {track} in {LIBRARY} at {} (main): lap 2 not judged", approved.short()),
            None => "no approved references (not a git checkout, or no `main`): lap 2 not judged".into(),
        });
    }
    for l in &laps {
        let k = l["lap"].as_u64().unwrap_or(0);
        let t = l["time_s"].as_f64();
        match window {
            Some([lo, hi]) if k == 2 => m.push(Metric::judged("lap_2_time", t, "s", Threshold::between(lo, hi, Source::new(SourceKind::Baseline, format!("{LIBRARY}#{track}.robot_lap")).at(approved.commit.clone()).note("the robot's measured lap +- 0.5 s")))),
            _ => m.push(Metric::info(format!("lap_{k}_time"), t, "s")),
        }
    }
    m.push(Metric::judged("valid_laps", n["valid"].as_f64(), "count", Threshold::at_least(laps.len() as f64, Source::new(SourceKind::Policy, "every lap driven is valid"))));
    m.push(Metric::info("real_time_factor", n["real_time_factor"].as_f64(), "x"));
    (m, review)
}

/// The track library: the robot lap windows.
const LIBRARY: &str = "data/tracks/library.toml";

/// A rendered run's numbers: the GPU against its budget (gated), the
/// latency chains against their targets (reported: the preview drives no
/// wheel), and the rest.
fn render_metrics(r: &Value) -> Vec<Metric> {
    let mut m = vec![Metric::info("fps", r["fps"].as_f64(), "fps")];
    for b in r["budget_ms"].as_array().into_iter().flatten() {
        let name = b["name"].as_str().unwrap_or("?");
        let item = if name == "frame" { "GPU_SHARE" } else { "PASS_SHARES" };
        let source = Source::new(SourceKind::Policy, format!("tools/drive/src/quality.rs#{item}")).note("share of a 240 Hz frame");
        m.push(Metric::judged(format!("gpu_{name}_{}", b["statistic"].as_str().unwrap_or("?")), b["measured"].as_f64(), "ms", Threshold::at_most(b["budget"].as_f64().unwrap_or(f64::NAN), source)));
    }
    for (key, item) in [("set_torque_to_write", "SET_TO_FORCE"), ("input_to_force_write", "INPUT_TO_FORCE")] {
        let c = &r["latency_ms"][key];
        let threshold = c["target_p99"].as_f64().map(|t| Threshold::at_most(t, Source::new(SourceKind::Policy, format!("crates/core/src/latency.rs#{item}")).note("reported, not gated")));
        m.push(Metric { name: format!("{key}_p99"), value: c["p99"].as_f64(), unit: "ms".into(), threshold, status: None });
    }
    m.push(Metric::info("physics_busy_p99", r["physics_busy_us"]["p99"].as_f64(), "us"));
    m.push(Metric::info("cpu_render_p99", r["cpu_render_p99_ms"].as_f64(), "ms"));
    m.push(Metric::info("ffb_late_ticks", r["ffb"]["late_ticks"].as_f64(), "count"));
    m.push(Metric::info("audio_underruns", r["audio_underruns"].as_f64(), "count"));
    m
}

/// A preview run's key numbers (the preview, a bench run, a perf run).
fn preview_numbers(r: &Value) -> Value {
    let lat = |k: &str| r["latency_ms"][k]["p99"].as_f64();
    json!({
        "quality": r["quality"],
        "adapter": r["adapter"],
        "fps": r["fps"].as_f64().map(|x| round(x, 1)),
        "gpu_frame_mean_ms": r["gpu_ms"]["frame_mean"].as_f64().map(|x| round(x, 4)),
        "gpu_frame_p99_ms": r["gpu_ms"]["frame_p99"].as_f64().map(|x| round(x, 4)),
        "gpu_passes_ms": r["gpu_ms"]["passes"],
        "budget_pass": r["budget_pass"],
        "cpu_render_p99_ms": r["cpu_render_p99_ms"].as_f64().map(|x| round(x, 3)),
        "set_torque_to_write_p99_ms": lat("set_torque_to_write"),
        "input_to_force_write_p99_ms": lat("input_to_force_write"),
        "input_to_present_p99_ms": lat("input_to_present"),
        "physics_busy_p99_us": r["physics_busy_us"]["p99"],
        "ffb_late_ticks": r["ffb"]["late_ticks"],
        "audio_underruns": r["audio_underruns"],
    })
}

fn preview_line(n: &Value) -> String {
    if n.get("fps").is_none_or(Value::is_null) {
        return "no summary".into();
    }
    let f = |k: &str| n[k].as_f64().unwrap_or(f64::NAN);
    format!(
        "{:.0} fps, GPU p99 {:.2} ms (budget {}), set_torque->write p99 {:.2} ms, physics p99 {:.0} us, underruns {}, {} shots",
        f("fps"),
        f("gpu_frame_p99_ms"),
        match n["budget_pass"].as_bool() {
            Some(true) => "PASS",
            Some(false) => "FAIL",
            None => "n/a",
        },
        f("set_torque_to_write_p99_ms"),
        f("physics_busy_p99_us"),
        n["audio_underruns"].as_u64().map_or("-".into(), |u| u.to_string()),
        n["shots"].as_u64().unwrap_or(0)
    )
}

fn lap_numbers(d: &Value) -> Value {
    let session = d["sessions"].as_array().and_then(|s| s.last()).cloned().unwrap_or(Value::Null);
    let laps: Vec<Value> = session["laps"].as_array().map_or_else(Vec::new, |l| l.iter().map(|l| json!({ "lap": l["lap"], "time_s": l["time_s"].as_f64().map(|x| round(x, 3)), "valid": l["valid"] })).collect());
    json!({
        "track": d["track"],
        "laps": laps,
        "valid": session["valid"],
        "best_s": session["best_s"].as_f64().map(|x| round(x, 3)),
        "robot_lap_window_s": d["robot_lap_window_s"],
        "real_time_factor": session["real_time_factor"].as_f64().map(|x| round(x, 1)),
        "checks": d["checks"],
    })
}

fn lap_line(n: &Value) -> String {
    let Some(laps) = n["laps"].as_array() else { return "no summary".into() };
    let times: Vec<String> = laps.iter().map(|l| format!("{:.3}{}", l["time_s"].as_f64().unwrap_or(0.0), if l["valid"] == true { "" } else { " INVALID" })).collect();
    let window = match n["robot_lap_window_s"].as_array().map(|w| w.iter().filter_map(Value::as_f64).collect::<Vec<_>>()) {
        Some(w) if w.len() == 2 => format!(" (window {:.2}..{:.2})", w[0], w[1]),
        _ => String::new(),
    };
    format!(
        "{}: {}/{} valid, laps {} s{window}, {:.0}x real time",
        n["track"].as_str().unwrap_or("?"),
        n["valid"].as_u64().unwrap_or(0),
        laps.len(),
        times.join(" / "),
        n["real_time_factor"].as_f64().unwrap_or(0.0)
    )
}

/// HEAD and whether the tree has changes.
fn git_state() -> Value {
    let git = |args: &[&str]| Command::new("git").args(args).output().ok().filter(|o| o.status.success()).map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string());
    json!({
        "head": git(&["rev-parse", "--short", "HEAD"]),
        "branch": git(&["rev-parse", "--abbrev-ref", "HEAD"]),
        "dirty": git(&["status", "--porcelain"]).is_some_and(|s| !s.is_empty()),
    })
}

pub(crate) fn round(x: f64, digits: i32) -> f64 {
    let k = 10f64.powi(digits);
    (x * k).round() / k
}

#[cfg(test)]
mod tests {
    use super::*;

    fn opts(args: &[&str]) -> Result<Options, String> {
        Options::parse(&args.iter().map(|s| s.to_string()).collect::<Vec<_>>())
    }

    #[test]
    fn the_steps_follow_the_flags() {
        assert_eq!(opts(&[]).unwrap().steps(), ["clippy", "test", "build", "lap", "preview"]);
        assert_eq!(opts(&["--long"]).unwrap().steps(), ["clippy", "test", "build", "lap", "preview", "long"]);
        assert_eq!(opts(&["--only", "long"]).unwrap().steps(), ["build", "long"]);
        assert_eq!(opts(&["--perf"]).unwrap().steps(), ["clippy", "test", "build", "lap", "preview", "bench", "perf"]);
        // The drive steps bring the build with them.
        assert_eq!(opts(&["--only", "perf,clippy"]).unwrap().steps(), ["clippy", "build", "perf"]);
        assert!(opts(&["--only", "drive"]).is_err());
        assert_eq!(opts(&["--quick"]).unwrap().steps(), ["clippy", "build", "lap", "preview"]);
        assert!(opts(&["--quick", "--perf"]).is_err());
        assert!(opts(&["--save-baseline"]).is_err());
        assert!(opts(&["--only", "perf", "--save-baseline"]).is_ok());
        assert!(opts(&["--track"]).is_err());
    }

    #[test]
    fn a_failing_test_becomes_a_check_that_reruns_just_it() {
        let log: Vec<String> = [
            "     Running unittests src\\lib.rs (target\\debug\\deps\\apex_evidence-0123abcd.exe)",
            "test sha256::tests::the_standard_test_vectors ... ok",
            "test tests::the_worst_check_decides ... FAILED",
            "",
            "failures:",
            "",
            "---- tests::the_worst_check_decides stdout ----",
            "thread 'tests::the_worst_check_decides' panicked at tools\\evidence\\src\\lib.rs:1:1:",
            "assertion failed",
            "",
            "failures:",
            "    tests::the_worst_check_decides",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        let checks = failing_tests(&log, "out/verify/test.log");
        assert_eq!(checks.len(), 1);
        let c = &checks[0];
        assert_eq!(c.id, "test.apex-evidence.tests::the_worst_check_decides");
        assert_eq!(c.status, Status::Fail);
        assert_eq!(c.rerun.as_deref(), Some("cargo test -p apex-evidence -- tests::the_worst_check_decides --exact"));
        assert!(c.failure.as_deref().unwrap().contains("assertion failed"));
    }

    #[test]
    fn a_step_becomes_a_check_in_the_schema() {
        let numbers = json!({ "track": "zandvoort", "laps": [{ "lap": 1, "time_s": 125.0, "valid": true }, { "lap": 2, "time_s": 123.0, "valid": true }], "valid": 2, "robot_lap_window_s": [120.94, 121.94], "real_time_factor": 40.0 });
        // No approved references: lap 2 is not judged, and needs review.
        let (metrics, review) = lap_metrics(&numbers, &refs::Approved::default());
        assert!(metrics.iter().all(|m| m.name != "lap_2_time" || m.status.is_none()));
        let out = Outcome { name: "lap", pass: true, metrics, review, log: "out/verify/lap.log".into(), ..Outcome::default() };
        let c = &out.checks()[0];
        assert_eq!((c.id.as_str(), c.status), ("verify.lap", Status::NeedsReview));
        assert!(c.review[0].contains("no approved references"));
        assert_eq!(c.evidence[0].path, "out/verify/lap.log");
        // A failed step stays failed whatever needs review.
        let failed = Outcome { name: "lap", pass: false, review: vec!["x".into()], ..Outcome::default() };
        assert_eq!(failed.checks()[0].status, Status::Fail);
        let o = opts(&["--only", "perf", "--track", "zandvoort"]).unwrap();
        assert_eq!(xtask_rerun(&["bench", "perf"], &o), "cargo xtask verify --only bench,perf --track zandvoort");
        assert_eq!(drive_rerun(&["lap", "3"], "out/verify/lap.json", &o), "cargo run --release -p apex-drive -- lap 3 --summary out/verify/lap.json --track zandvoort");
    }

    #[test]
    fn diagnostics_keep_the_errors_and_their_lines() {
        let log: Vec<String> = ["   Compiling a", "warning: unused variable: `x`", "  --> src/a.rs:1:5", "", "error[E0308]: mismatched types", "  --> src/b.rs:2:1", "", "error: could not compile `a`"].iter().map(|s| s.to_string()).collect();
        assert_eq!(diagnostics(&log, 40), "warning: unused variable: `x`\n  --> src/a.rs:1:5\nerror[E0308]: mismatched types\n  --> src/b.rs:2:1");
    }
}
