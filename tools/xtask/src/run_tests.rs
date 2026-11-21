//! `cargo xtask test`: the workspace's tests, the test binaries side by
//! side.
//!
//! `cargo test --workspace` runs its ~40 test binaries one after another,
//! each using every thread only while its own slowest test lasts; the
//! long ones (drive's robot laps, apex-props, the GPU tests that queue on
//! the machine-wide lock) set the pace, and most of the run the machine
//! waits on one test. Here the binaries are built as cargo builds them
//! (`cargo test --no-run`), then run `--jobs` at a time, the slowest of
//! the last run first (their times in `out/test/times.json`), and the doc
//! tests beside them: 97 s -> ~46 s on the 9800X3D.
//!
//! Each binary's output is printed whole when it ends, as `cargo test`
//! prints it (its `Running ...` line, then libtest's output), so the
//! verify step's parser and the failing tests' rerun commands read it the
//! same way. Each runs in its package's directory with
//! `CARGO_MANIFEST_DIR` set, as under cargo. The GPU tests take the
//! machine-wide GPU lock (apex_platform::gpu_lock) one at a time anyway,
//! so the binaries that take it run one after another in one lane.

use serde_json::Value;
use std::collections::BTreeMap;
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, Stdio};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc;
use std::time::Instant;

pub const USAGE: &str = "usage: cargo xtask test [-p PKG]... [--jobs N] [--no-doc] [-- TEST_ARGS]

  The workspace's tests (`cargo test --workspace`), the test binaries run
  side by side, the slowest first; prints each binary's output when it
  ends and a summary, exit 0 when every test passes, 101 otherwise.

  -p, --package PKG   only this package (repeatable)
  --jobs N            test binaries at a time (default: half the threads)
  --no-doc            skip the doc tests
  -- TEST_ARGS        passed to every test binary (and the doc tests),
                      e.g. a name filter or --ignored

Times: out/test/times.json (each binary's last run, for the order).";

/// Where each binary's last time is kept (for the order).
const TIMES: &str = "out/test/times.json";

#[derive(Debug, Default)]
struct Options {
    packages: Vec<String>,
    jobs: Option<usize>,
    doc: bool,
    test_args: Vec<String>,
}

impl Options {
    fn parse(args: &[String]) -> Result<Self, String> {
        let mut o = Options { doc: true, ..Options::default() };
        let mut it = args.iter();
        while let Some(a) = it.next() {
            match a.as_str() {
                "-p" | "--package" => o.packages.push(it.next().ok_or("-p needs a package")?.clone()),
                "--jobs" | "-j" => {
                    let n: usize = it.next().and_then(|s| s.parse().ok()).ok_or("--jobs needs a number")?;
                    o.jobs = Some(n.max(1));
                }
                "--no-doc" => o.doc = false,
                "--" => {
                    o.test_args = it.by_ref().cloned().collect();
                }
                other => return Err(format!("unknown argument {other}")),
            }
        }
        Ok(o)
    }

    /// `--workspace` or the `-p` packages, as cargo arguments.
    fn selection(&self) -> Vec<String> {
        if self.packages.is_empty() {
            vec!["--workspace".into()]
        } else {
            self.packages.iter().flat_map(|p| ["-p".to_string(), p.clone()]).collect()
        }
    }
}

/// A test binary cargo built.
#[derive(Debug)]
struct Binary {
    /// Package and target, e.g. `apex-render/exposure` (the times' key).
    key: String,
    package: String,
    /// What cargo's `Running` line names: `unittests src\lib.rs`.
    what: String,
    exe: PathBuf,
    dir: PathBuf,
    /// It takes the machine-wide GPU lock.
    gpu: bool,
}

/// A job: test binaries one after another, or the doc tests (`cargo test
/// --doc`).
#[derive(Debug)]
enum Job {
    Binaries(Vec<Binary>),
    Doc,
}

impl Job {
    /// How long it took last time (unknown: infinite, so a new binary
    /// starts early in case it is slow).
    fn last(&self, last: &BTreeMap<String, f64>) -> f64 {
        let t = |key: &str| last.get(key).copied().unwrap_or(f64::INFINITY);
        match self {
            Job::Binaries(bs) => bs.iter().map(|b| t(&b.key)).sum(),
            Job::Doc => t(DOC),
        }
    }
}

/// The doc tests' key in the times.
const DOC: &str = "doc-tests";

/// The jobs: the test binaries that take the machine-wide GPU lock (an
/// integration test whose source names `gpu_lock`) in one lane, one after
/// another: run side by side, all but one would only wait on the lock,
/// holding a slot (and their times, the waits, would put them first next
/// time). Every other binary a job of its own.
fn jobs(binaries: Vec<Binary>, doc: bool) -> Vec<Job> {
    let (gpu, rest): (Vec<Binary>, Vec<Binary>) = binaries.into_iter().partition(|b| b.gpu);
    let mut jobs: Vec<Job> = rest.into_iter().map(|b| Job::Binaries(vec![b])).collect();
    if !gpu.is_empty() {
        jobs.push(Job::Binaries(gpu));
    }
    if doc {
        jobs.push(Job::Doc);
    }
    jobs
}

/// What a job did.
#[derive(Debug)]
struct Done {
    key: String,
    ok: bool,
    seconds: f64,
    /// Its whole output, `cargo test`'s way.
    text: String,
    passed: u64,
    failed: u64,
    ignored: u64,
}

pub fn main(args: &[String]) -> ExitCode {
    if args.iter().any(|a| a == "--help" || a == "-h") {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    let o = match Options::parse(args) {
        Ok(o) => o,
        Err(e) => {
            eprintln!("xtask test: {e}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    let started = Instant::now();
    let Some(binaries) = build(&o) else { return ExitCode::from(101) };
    let built = started.elapsed().as_secs_f64();
    let last: BTreeMap<String, f64> = std::fs::read_to_string(TIMES).ok().and_then(|s| serde_json::from_str(&s).ok()).unwrap_or_default();
    let (count, gpu) = (binaries.len(), binaries.iter().filter(|b| b.gpu).count());
    let mut jobs = jobs(binaries, o.doc);
    // Slowest first (stable: ties keep cargo's order).
    jobs.sort_by(|a, b| b.last(&last).total_cmp(&a.last(&last)));
    let threads = std::thread::available_parallelism().map_or(8, |n| n.get());
    let workers = o.jobs.unwrap_or((threads / 2).max(1)).min(jobs.len().max(1));
    eprintln!(
        "xtask test: {count} test binaries ({gpu} on the GPU, one after another){}, {workers} at a time",
        if o.doc { " and the doc tests" } else { "" }
    );

    let next = AtomicUsize::new(0);
    let (tx, rx) = mpsc::channel::<Done>();
    let mut done: Vec<Done> = Vec::new();
    std::thread::scope(|s| {
        for _ in 0..workers {
            let (tx, next, jobs, o) = (tx.clone(), &next, &jobs, &o);
            s.spawn(move || {
                while let Some(job) = jobs.get(next.fetch_add(1, Ordering::Relaxed)) {
                    let sent = match job {
                        Job::Binaries(bs) => bs.iter().all(|b| tx.send(run_binary(b, o)).is_ok()),
                        Job::Doc => tx.send(run_doc(o)).is_ok(),
                    };
                    if !sent {
                        break;
                    }
                }
            });
        }
        drop(tx);
        let stdout = std::io::stdout();
        for d in rx {
            let mut out = stdout.lock();
            let _ = out.write_all(d.text.as_bytes());
            let _ = out.flush();
            done.push(d);
        }
    });

    // The times, for the next run's order (a filtered run's are partial).
    if o.test_args.is_empty() {
        let mut times = last;
        times.extend(done.iter().map(|d| (d.key.clone(), (d.seconds * 10.0).round() / 10.0)));
        let _ = std::fs::create_dir_all(Path::new(TIMES).parent().unwrap_or(Path::new(".")));
        let _ = std::fs::write(TIMES, serde_json::to_string_pretty(&times).unwrap_or_default());
    }
    summary(&mut done, built, started.elapsed().as_secs_f64())
}

/// `cargo test --no-run`: builds every test binary (the build's output
/// on stderr, as cargo prints it) and lists them; None if it failed.
fn build(o: &Options) -> Option<Vec<Binary>> {
    let mut cmd = super::cargo();
    cmd.args(["test", "--no-run", "--message-format=json-render-diagnostics"]).args(o.selection());
    let mut child = match cmd.stdin(Stdio::null()).stdout(Stdio::piped()).stderr(Stdio::inherit()).spawn() {
        Ok(c) => c,
        Err(e) => {
            eprintln!("xtask test: could not start cargo: {e}");
            return None;
        }
    };
    let mut binaries = Vec::new();
    for line in BufReader::new(child.stdout.take()?).lines().map_while(Result::ok) {
        let Ok(m) = serde_json::from_str::<Value>(&line) else { continue };
        if m["reason"] != "compiler-artifact" || m["profile"]["test"] != true {
            continue;
        }
        let Some(exe) = m["executable"].as_str() else { continue };
        let package = package_name(m["package_id"].as_str().unwrap_or_default());
        let dir = m["manifest_path"].as_str().map(PathBuf::from).and_then(|p| p.parent().map(Path::to_path_buf)).unwrap_or_default();
        let target = m["target"]["name"].as_str().unwrap_or_default();
        let src = m["target"]["src_path"].as_str().map(PathBuf::from).unwrap_or_default();
        let rel = src.strip_prefix(&dir).unwrap_or(&src).display().to_string();
        let unit = m["target"]["kind"].as_array().is_some_and(|k| k.iter().any(|k| k != "test"));
        let gpu = !unit && std::fs::read_to_string(&src).is_ok_and(|s| s.contains("gpu_lock"));
        binaries.push(Binary {
            gpu,
            key: format!("{package}/{target}{}", if unit { "" } else { " (test)" }),
            package,
            what: if unit { format!("unittests {rel}") } else { rel },
            exe: PathBuf::from(exe),
            dir,
        });
    }
    match child.wait() {
        Ok(s) if s.success() => Some(binaries),
        _ => {
            eprintln!("xtask test: the build failed");
            None
        }
    }
}

/// The package's name in a cargo package id:
/// `path+file:///C:/x/crates/core#apex-core@0.1.0` or `...#0.1.0` (the
/// directory's name then).
fn package_name(id: &str) -> String {
    let (path, frag) = id.rsplit_once('#').unwrap_or((id, ""));
    match frag.split_once('@') {
        Some((name, _)) => name.to_string(),
        None => path.rsplit('/').next().unwrap_or(path).to_string(),
    }
}

/// Runs a test binary to its end, as cargo would.
fn run_binary(b: &Binary, o: &Options) -> Done {
    let t0 = Instant::now();
    let mut cmd = Command::new(&b.exe);
    cmd.args(&o.test_args).current_dir(&b.dir).env("CARGO_MANIFEST_DIR", &b.dir).env("CARGO_PKG_NAME", &b.package);
    let output = cmd.stdin(Stdio::null()).output();
    let seconds = t0.elapsed().as_secs_f64();
    // cargo's own line (its path relative to the workspace).
    let shown = b.exe.strip_prefix(std::env::current_dir().unwrap_or_default()).unwrap_or(&b.exe).display().to_string();
    let head = format!("     Running {} ({shown})\n", b.what);
    let (ok, body) = match output {
        Ok(out) => (out.status.success(), format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr))),
        Err(e) => (false, format!("could not start: {e}\n")),
    };
    done(&b.key, ok, seconds, head, body)
}

/// Runs the doc tests (`cargo test --doc`).
fn run_doc(o: &Options) -> Done {
    let t0 = Instant::now();
    let mut cmd = super::cargo();
    cmd.args(["test", "--doc"]).args(o.selection());
    if !o.test_args.is_empty() {
        cmd.arg("--").args(&o.test_args);
    }
    let output = cmd.stdin(Stdio::null()).output();
    let seconds = t0.elapsed().as_secs_f64();
    // cargo's "Doc-tests x" lines and compile errors are on stderr, the
    // results on stdout; captured apart, they can't be put back in order,
    // so stderr first.
    let (ok, body) = match output {
        Ok(out) => (out.status.success(), format!("{}{}", String::from_utf8_lossy(&out.stderr), String::from_utf8_lossy(&out.stdout))),
        Err(e) => (false, format!("could not start cargo: {e}\n")),
    };
    done(DOC, ok, seconds, String::new(), body)
}

/// A job's result from its output: libtest's counts.
fn done(key: &str, ok: bool, seconds: f64, head: String, body: String) -> Done {
    let (mut passed, mut failed, mut ignored) = (0, 0, 0);
    for l in body.lines().filter_map(|l| l.strip_prefix("test result: ")) {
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
    let text = format!("{head}{body}{}", if body.ends_with('\n') || body.is_empty() { "" } else { "\n" });
    Done { key: key.to_string(), ok, seconds, text, passed, failed, ignored }
}

/// Prints the totals, the slowest binaries and what failed.
fn summary(done: &mut [Done], built: f64, wall: f64) -> ExitCode {
    let sum = |f: fn(&Done) -> u64| done.iter().map(f).sum::<u64>();
    let (passed, failed, ignored) = (sum(|d| d.passed), sum(|d| d.failed), sum(|d| d.ignored));
    let serial: f64 = done.iter().map(|d| d.seconds).sum();
    done.sort_by(|a, b| b.seconds.total_cmp(&a.seconds));
    println!();
    println!("slowest test binaries:");
    for d in done.iter().take(5) {
        println!("  {:6.1} s  {}", d.seconds, d.key);
    }
    let bad: Vec<&Done> = done.iter().filter(|d| !d.ok).collect();
    for d in &bad {
        let why = if d.failed > 0 { format!("{} tests failed", d.failed) } else { "no test failed: it crashed, or did not build".into() };
        println!("FAILED: {} ({why})", d.key);
    }
    println!(
        "xtask test: {passed} passed, {failed} failed, {ignored} ignored; {} of {} jobs ok; build {built:.0} s, tests {:.0} s ({serial:.0} s one after another), {wall:.0} s in all",
        done.len() - bad.len(),
        done.len(),
        wall - built,
    );
    if bad.is_empty() { ExitCode::SUCCESS } else { ExitCode::from(101) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn package_names_from_ids() {
        assert_eq!(package_name("path+file:///C:/x/crates/core#apex-core@0.1.0"), "apex-core");
        assert_eq!(package_name("path+file:///C:/x/tools/xtask#0.1.0"), "xtask");
    }

    #[test]
    fn options() {
        let args = |a: &[&str]| a.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let o = Options::parse(&args(&["-p", "apex-core", "--jobs", "3", "--", "lap", "--exact"])).unwrap();
        assert_eq!((o.packages.as_slice(), o.jobs, o.doc, o.test_args.as_slice()), (&["apex-core".to_string()][..], Some(3), true, &["lap".to_string(), "--exact".to_string()][..]));
        assert_eq!(o.selection(), ["-p", "apex-core"]);
        assert_eq!(Options::parse(&[]).unwrap().selection(), ["--workspace"]);
        assert!(Options::parse(&args(&["--bogus"])).is_err());
    }
}
