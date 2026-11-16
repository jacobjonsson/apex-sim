//! Project tasks, run as `cargo xtask TASK` (the alias is in
//! .cargo/config.toml).
//!
//! `cargo xtask verify [--quick] [--perf] [--save-baseline] [--only
//! STEP[,STEP]] [--track ID] [--repeats N]` checks a change in one
//! command, in order, each step logged to `out/verify/<step>.log`:
//!
//! - `clippy`: `cargo clippy --workspace --all-targets -- -D warnings`
//! - `test`: `cargo test --workspace`
//! - `build`: `cargo build --release -p apex-drive` (for the steps below)
//! - `lap`: `drive lap 3`: every lap valid, lap 2 in the track's
//!   `robot_lap` window
//! - `preview`: `drive preview 10 --shots out/verify/shots`: renders, the
//!   GPU within its budget
//! - with `--perf`, `bench`: `drive bench 8 --skies june` (the three
//!   quality presets on triple screens with 24 cars), and `perf`: `drive
//!   preview 12 --field 12` three times (`--repeats`), the medians of its
//!   FFB, physics, render and audio timings; then the gate compares them
//!   with this machine's baseline in data/perf/baseline.toml (see perf.rs)
//!
//! `--quick` (under a minute when the release build is warm, about two
//! after a change to drive): clippy, `drive lap 1` and `drive preview 5`;
//! no tests (the workspace's take about five minutes on a busy machine,
//! and which crates a change touches says little: run the full verify
//! before committing). `--only` runs just the steps
//! named (any of the above, `bench` and `perf` too). `--save-baseline`
//! (with the perf steps) stores this run's numbers as the machine's
//! baseline. `--track ID` drives the lap, preview, bench and perf steps
//! there.
//!
//! Writes `out/verify/summary.json` (each step: name, pass, seconds, key
//! numbers, log, failure excerpt; the perf gate's comparisons), prints a
//! table and exits non-zero if any step failed. Never runs `drive`
//! itself, `drive menu`, `calibrate` or `ffb-spike`: only the modes that
//! touch no device.
//!
//! `cargo xtask ab BASE_REF [RUN ...]` runs the same commands on a base
//! commit (built once in a shared cache) and on the working tree and
//! prints before -> after tables, also as Markdown for a closing comment
//! (ab/mod.rs; `cargo xtask ab --help`).

mod ab;
mod perf;

use serde_json::{Value, json};
use std::fs::{self, File};
use std::io::{BufRead, BufReader};
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, Stdio};
use std::time::Instant;

const OUT: &str = "out/verify";

const USAGE: &str = "usage: cargo xtask verify [--quick] [--perf] [--save-baseline] [--only STEP[,STEP]] [--track ID] [--repeats N]

  steps: clippy, test, build, lap, preview; with --perf also bench, perf
  --quick           clippy, lap 1, preview 5 (no tests)
  --perf            also the bench and the field preview, gated against
                    this machine's baseline (data/perf/baseline.toml)
  --save-baseline   store this run's perf numbers as the baseline
  --only STEPS      just these steps (comma list)
  --track ID        lap, preview, bench and perf on this track
  --repeats N       field previews for the perf medians (default 3)

Results: out/verify/summary.json, logs out/verify/<step>.log.

       cargo xtask ab BASE_REF [RUN ...] [--repeats N] [--profile P] [-- ARGS]
  before -> after: the same runs on BASE_REF and the working tree
  (`cargo xtask ab --help`).";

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
        Some("ab") => ab::main(&args[1..]),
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
    quick: bool,
    perf: bool,
    save_baseline: bool,
    only: Option<Vec<String>>,
    track: Option<String>,
    repeats: usize,
}

const STEPS: [&str; 7] = ["clippy", "test", "build", "lap", "preview", "bench", "perf"];

impl Options {
    fn parse(args: &[String]) -> Result<Self, String> {
        let mut o = Self { repeats: 3, ..Self::default() };
        let mut it = args.iter();
        while let Some(a) = it.next() {
            let mut value = |what: &str| it.next().filter(|v| !v.starts_with("--")).cloned().ok_or(format!("{a} needs {what}"));
            match a.as_str() {
                "--quick" => o.quick = true,
                "--perf" => o.perf = true,
                "--save-baseline" => o.save_baseline = true,
                "--only" => {
                    let steps: Vec<String> = value("a list of steps")?.split(',').map(|s| s.trim().to_string()).collect();
                    if let Some(bad) = steps.iter().find(|s| !STEPS.contains(&s.as_str())) {
                        return Err(format!("--only: no step {bad:?} (steps: {})", STEPS.join(", ")));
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
            None if self.quick => !matches!(s, "test" | "bench" | "perf"),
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

const DRIVE_STEPS: [&str; 4] = ["lap", "preview", "bench", "perf"];

/// What a step did.
#[derive(Debug)]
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
}

impl Outcome {
    fn json(&self) -> Value {
        json!({ "name": self.name, "pass": self.pass, "seconds": round(self.seconds, 1), "numbers": self.numbers, "log": self.log, "failure": self.failure })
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
            step => match &drive_exe {
                Some(exe) => drive_step(step, exe, &log, o, &mut perf_runs),
                None => Outcome::failed(name, &log, "not run: the release build of apex-drive failed"),
            },
        };
        out.seconds = t0.elapsed().as_secs_f64();
        println!("{} in {:.0} s  {}", if out.pass { "PASS" } else { "FAIL" }, out.seconds, out.line);
        outcomes.push(out);
    }
    let gate = (!perf_runs.is_empty()).then(|| perf::gate(&perf_runs, o.save_baseline));
    if let Some(g) = &gate {
        outcomes.push(g.outcome());
    }
    let pass = outcomes.iter().all(|s| s.pass);
    let summary = json!({
        "pass": pass,
        "seconds": round(started.elapsed().as_secs_f64(), 1),
        "options": { "quick": o.quick, "perf": o.perf, "only": o.only, "track": o.track, "save_baseline": o.save_baseline, "repeats": o.repeats },
        "git": git_state(),
        "steps": outcomes.iter().map(Outcome::json).collect::<Vec<_>>(),
        "perf": gate.as_ref().map(perf::Gate::json),
    });
    let path = format!("{OUT}/summary.json");
    if let Err(e) = fs::write(&path, serde_json::to_string_pretty(&summary).unwrap_or_default() + "\n") {
        eprintln!("xtask verify: cannot write {path}: {e}");
    }
    print_table(&outcomes, started.elapsed().as_secs_f64(), &path);
    if let Some(g) = &gate {
        g.print();
    }
    let failed: Vec<&Outcome> = outcomes.iter().filter(|s| !s.pass).collect();
    if failed.is_empty() {
        println!("verify: PASS");
        ExitCode::SUCCESS
    } else {
        println!("verify: FAIL ({})", failed.iter().map(|s| s.name).collect::<Vec<_>>().join(", "));
        for s in failed {
            if let Some(f) = &s.failure {
                println!("\n--- {} ({}) ---\n{}", s.name, s.log, f.trim_end());
            }
        }
        ExitCode::FAILURE
    }
}

fn print_table(outcomes: &[Outcome], seconds: f64, path: &str) {
    println!("\n  step      result   time  numbers");
    for s in outcomes {
        println!("  {:<9} {:<6} {:>5.0} s  {}", s.name, if s.pass { "PASS" } else { "FAIL" }, s.seconds, s.line);
    }
    println!("  {:<9} {:<6} {:>5.0} s  {path}", "total", if outcomes.iter().all(|s| s.pass) { "PASS" } else { "FAIL" }, seconds);
}

impl Outcome {
    fn failed(name: &'static str, log: &str, why: &str) -> Self {
        Self { name, pass: false, seconds: 0.0, numbers: json!({}), line: why.to_string(), log: log.to_string(), failure: Some(why.to_string()) }
    }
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

fn clippy(log: &str) -> Outcome {
    let ok = run_logged(cargo().args(["clippy", "--workspace", "--all-targets", "--", "-D", "warnings"]), log);
    let lines = read_log(log);
    let count = |p: &str| lines.iter().filter(|l| l.starts_with(p) && !l.contains("generated") && !l.starts_with("error: could not compile") && !l.starts_with("warning: build failed")).count();
    let (errors, warnings) = (count("error"), count("warning"));
    let failure = (!ok).then(|| {
        let d = diagnostics(&lines, 40);
        if d.is_empty() { tail(&lines, 20) } else { d }
    });
    Outcome { name: "clippy", pass: ok, seconds: 0.0, numbers: json!({ "errors": errors, "warnings": warnings }), line: format!("{errors} errors, {warnings} warnings (-D warnings)"), log: log.into(), failure }
}

/// `cargo test --workspace`.
fn test(log: &str) -> Outcome {
    let ok = run_logged(cargo().args(["test", "--workspace"]), log);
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
    Outcome {
        name: "test",
        pass: ok,
        seconds: 0.0,
        numbers: json!({ "passed": passed, "failed": failed, "ignored": ignored, "failing": failing }),
        line: format!("{passed} passed, {failed} failed, {ignored} ignored"),
        log: log.into(),
        failure,
    }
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
    (Outcome { name: "build", pass, seconds: 0.0, numbers: json!({ "drive": exe }), line, log: log.into(), failure }, exe)
}

/// Runs `drive ARGS --summary FILE` (and `--track`); its summary, or why
/// there is none.
fn run_drive(exe: &Path, args: &[&str], summary: &str, log: &str, o: &Options) -> (bool, Option<Value>) {
    let _ = fs::remove_file(summary);
    let mut cmd = Command::new(exe);
    cmd.args(args).args(["--summary", summary]);
    if let Some(t) = &o.track {
        cmd.args(["--track", t]);
    }
    let ok = run_logged(&mut cmd, log);
    let doc = fs::read_to_string(summary).ok().and_then(|s| serde_json::from_str::<Value>(&s).ok());
    (ok, doc)
}

/// The drive summary's failure, else the log's end.
fn drive_failure(doc: Option<&Value>, log: &str) -> String {
    let lines = read_log(log);
    match doc.and_then(|d| d["failure"].as_str()) {
        Some(f) => format!("{f}\n(log: {log})\n{}", tail(&lines, 8)),
        None => tail(&lines, 20),
    }
}

fn drive_step(step: &'static str, exe: &Path, log: &str, o: &Options, runs: &mut perf::Runs) -> Outcome {
    match step {
        "lap" => {
            let laps = if o.quick { "1" } else { "3" };
            let summary = format!("{OUT}/lap.json");
            let (ok, doc) = run_drive(exe, &["lap", laps], &summary, log, o);
            let pass = ok && doc.as_ref().is_some_and(|d| d["pass"] == true);
            let numbers = doc.as_ref().map_or(json!({}), lap_numbers);
            let line = lap_line(&numbers);
            Outcome { name: step, pass, seconds: 0.0, numbers, line, log: log.into(), failure: (!pass).then(|| drive_failure(doc.as_ref(), log)) }
        }
        "preview" => {
            let seconds = if o.quick { "5" } else { "10" };
            let summary = format!("{OUT}/preview.json");
            let shots = format!("{OUT}/shots");
            let (ok, doc) = run_drive(exe, &["preview", seconds, "--shots", &shots, "--volume", "0"], &summary, log, o);
            let pass = ok && doc.as_ref().is_some_and(|d| d["pass"] == true);
            let numbers = doc.as_ref().map_or(json!({}), |d| {
                let mut n = preview_numbers(&d["preview"]);
                n["shots"] = json!(d["shots"].as_array().map_or(0, Vec::len));
                n["shots_dir"] = json!(shots);
                n
            });
            let line = preview_line(&numbers);
            Outcome { name: step, pass, seconds: 0.0, numbers, line, log: log.into(), failure: (!pass).then(|| drive_failure(doc.as_ref(), log)) }
        }
        "bench" => {
            let summary = format!("{OUT}/bench.json");
            let (ok, doc) = run_drive(exe, &["bench", perf::BENCH_SECONDS, "--skies", "june"], &summary, log, o);
            let presets: Vec<Value> = doc.as_ref().and_then(|d| d["runs"].as_array()).map_or_else(Vec::new, |r| r.iter().map(preview_numbers).collect());
            // The bench is here for the gate: a run that finished every
            // preset passes, its own GPU budget (triple screens, 24 cars,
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
            Outcome { name: step, pass, seconds: 0.0, numbers: json!({ "presets": presets }), line, log: log.into(), failure: (!pass).then(|| drive_failure(doc.as_ref(), log)) }
        }
        "perf" => {
            let mut pass = true;
            let mut failure = None;
            let mut each = Vec::new();
            for k in 0..o.repeats {
                let summary = format!("{OUT}/perf-{}.json", k + 1);
                let run_log = format!("{OUT}/perf-{}.log", k + 1);
                let (ok, doc) = run_drive(exe, &["preview", perf::PERF_SECONDS, "--field", perf::PERF_FIELD, "--volume", "0"], &summary, &run_log, o);
                // A field preview over the GPU budget still times the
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
            let _ = fs::write(log, format!("{} field previews: {OUT}/perf-N.log, summaries {OUT}/perf-N.json\n", o.repeats));
            let numbers: Vec<Value> = each.iter().map(|d| preview_numbers(&d["preview"])).collect();
            let line = match perf::median_line(&numbers) {
                Some(l) => format!("{} runs, {} cars: {l}", numbers.len(), perf::PERF_FIELD),
                None => "no run measured".into(),
            };
            runs.previews = each;
            Outcome { name: step, pass: pass && !runs.previews.is_empty(), seconds: 0.0, numbers: json!({ "runs": numbers }), line, log: log.into(), failure }
        }
        _ => Outcome::failed(step, log, "unknown step"),
    }
}

/// A preview run's key numbers (the preview, a bench run, a field run).
fn preview_numbers(r: &Value) -> Value {
    let lat = |k: &str| r["latency_ms"][k]["p99"].as_f64();
    json!({
        "quality": r["quality"],
        "cars": r["cars"],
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
    fn diagnostics_keep_the_errors_and_their_lines() {
        let log: Vec<String> = ["   Compiling a", "warning: unused variable: `x`", "  --> src/a.rs:1:5", "", "error[E0308]: mismatched types", "  --> src/b.rs:2:1", "", "error: could not compile `a`"].iter().map(|s| s.to_string()).collect();
        assert_eq!(diagnostics(&log, 40), "warning: unused variable: `x`\n  --> src/a.rs:1:5\nerror[E0308]: mismatched types\n  --> src/b.rs:2:1");
    }
}
