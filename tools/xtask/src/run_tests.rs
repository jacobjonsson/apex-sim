use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};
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

    fn selection(&self) -> Vec<String> {
        if self.packages.is_empty() {
            vec!["--workspace".into()]
        } else {
            self.packages.iter().flat_map(|p| ["-p".to_string(), p.clone()]).collect()
        }
    }

    fn doc_selection(&self, with_library: &BTreeSet<String>) -> Option<Vec<String>> {
        if self.packages.is_empty() {
            return Some(vec!["--workspace".into()]);
        }
        let named: Vec<String> = self.packages.iter().filter(|p| with_library.contains(*p)).flat_map(|p| ["-p".to_string(), p.clone()]).collect();
        (!named.is_empty()).then_some(named)
    }
}

fn packages_with_library() -> BTreeSet<String> {
    let out = super::cargo().args(["metadata", "--no-deps", "--format-version", "1"]).stdin(Stdio::null()).stderr(Stdio::null()).output();
    let Some(v) = out.ok().and_then(|o| serde_json::from_slice::<Value>(&o.stdout).ok()) else { return BTreeSet::new() };
    v["packages"].as_array().into_iter().flatten().filter(|p| has_library(&p["targets"])).filter_map(|p| p["name"].as_str().map(str::to_string)).collect()
}

fn has_library(targets: &Value) -> bool {
    let library = |k: &Value| k.as_str().is_some_and(|k| matches!(k, "lib" | "rlib" | "dylib" | "proc-macro"));
    targets.as_array().into_iter().flatten().any(|t| t["kind"].as_array().into_iter().flatten().any(library))
}

#[derive(Debug)]
struct Binary {
    key: String,
    package: String,
    what: String,
    exe: PathBuf,
    dir: PathBuf,
    gpu: bool,
}

#[derive(Debug)]
enum Job {
    Binaries(Vec<Binary>),
    Doc(Vec<String>),
}

impl Job {
    fn last(&self, last: &BTreeMap<String, f64>) -> f64 {
        let t = |key: &str| last.get(key).copied().unwrap_or(f64::INFINITY);
        match self {
            Job::Binaries(bs) => bs.iter().map(|b| t(&b.key)).sum(),
            Job::Doc(_) => t(DOC),
        }
    }
}

const DOC: &str = "doc-tests";

fn jobs(binaries: Vec<Binary>, doc: Option<Vec<String>>) -> Vec<Job> {
    let (gpu, rest): (Vec<Binary>, Vec<Binary>) = binaries.into_iter().partition(|b| b.gpu);
    let mut jobs: Vec<Job> = rest.into_iter().map(|b| Job::Binaries(vec![b])).collect();
    if !gpu.is_empty() {
        jobs.push(Job::Binaries(gpu));
    }
    if let Some(selection) = doc {
        jobs.push(Job::Doc(selection));
    }
    jobs
}

#[derive(Debug)]
struct Done {
    key: String,
    ok: bool,
    seconds: f64,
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
    let doc = if o.doc { o.doc_selection(&packages_with_library()) } else { None };
    if o.doc && doc.is_none() {
        eprintln!("xtask test: no doc tests: none of {} has a library", o.packages.join(", "));
    }
    let doc_tests = doc.is_some();
    let mut jobs = jobs(binaries, doc);
    jobs.sort_by(|a, b| b.last(&last).total_cmp(&a.last(&last)));
    let threads = std::thread::available_parallelism().map_or(8, |n| n.get());
    let workers = o.jobs.unwrap_or((threads / 2).max(1)).min(jobs.len().max(1));
    eprintln!(
        "xtask test: {count} test binaries ({gpu} on the GPU, one after another){}, {workers} at a time",
        if doc_tests { " and the doc tests" } else { "" }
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
                        Job::Doc(selection) => tx.send(run_doc(selection, o)).is_ok(),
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

    if o.test_args.is_empty() {
        let mut times = last;
        times.extend(done.iter().map(|d| (d.key.clone(), (d.seconds * 10.0).round() / 10.0)));
        let _ = std::fs::create_dir_all(Path::new(TIMES).parent().unwrap_or(Path::new(".")));
        let _ = std::fs::write(TIMES, serde_json::to_string_pretty(&times).unwrap_or_default());
    }
    summary(&mut done, built, started.elapsed().as_secs_f64())
}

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

fn package_name(id: &str) -> String {
    let (path, frag) = id.rsplit_once('#').unwrap_or((id, ""));
    match frag.split_once('@') {
        Some((name, _)) => name.to_string(),
        None => path.rsplit('/').next().unwrap_or(path).to_string(),
    }
}

fn run_binary(b: &Binary, o: &Options) -> Done {
    let t0 = Instant::now();
    let mut cmd = Command::new(&b.exe);
    cmd.args(&o.test_args).current_dir(&b.dir).env("CARGO_MANIFEST_DIR", &b.dir).env("CARGO_PKG_NAME", &b.package);
    let output = cmd.stdin(Stdio::null()).output();
    let seconds = t0.elapsed().as_secs_f64();
    let shown = b.exe.strip_prefix(std::env::current_dir().unwrap_or_default()).unwrap_or(&b.exe).display().to_string();
    let head = format!("     Running {} ({shown})\n", b.what);
    let (ok, body) = match output {
        Ok(out) => (out.status.success(), format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr))),
        Err(e) => (false, format!("could not start: {e}\n")),
    };
    done(&b.key, ok, seconds, head, body)
}

fn run_doc(selection: &[String], o: &Options) -> Done {
    let t0 = Instant::now();
    let mut cmd = super::cargo();
    cmd.args(["test", "--doc"]).args(selection);
    if !o.test_args.is_empty() {
        cmd.arg("--").args(&o.test_args);
    }
    let output = cmd.stdin(Stdio::null()).output();
    let seconds = t0.elapsed().as_secs_f64();
    let (ok, body) = match output {
        Ok(out) => (out.status.success(), format!("{}{}", String::from_utf8_lossy(&out.stderr), String::from_utf8_lossy(&out.stdout))),
        Err(e) => (false, format!("could not start cargo: {e}\n")),
    };
    done(DOC, ok, seconds, String::new(), body)
}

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

    #[test]
    fn doc_tests_only_for_packages_with_a_library() {
        let args = |a: &[&str]| a.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let libs: BTreeSet<String> = ["apex-core".to_string()].into();
        let o = Options::parse(&args(&["-p", "xtask", "-p", "apex-chassis-rig"])).unwrap();
        assert_eq!(o.doc_selection(&libs), None);
        let o = Options::parse(&args(&["-p", "xtask", "-p", "apex-core"])).unwrap();
        assert_eq!(o.doc_selection(&libs), Some(args(&["-p", "apex-core"])));
        assert_eq!(Options::parse(&[]).unwrap().doc_selection(&BTreeSet::new()), Some(args(&["--workspace"])));
    }

    #[test]
    fn library_target_kinds() {
        assert!(has_library(&serde_json::json!([{"kind": ["bin"]}, {"kind": ["lib"]}])));
        assert!(has_library(&serde_json::json!([{"kind": ["proc-macro"]}])));
        assert!(!has_library(&serde_json::json!([{"kind": ["bin"]}, {"kind": ["test"]}])));
    }
}
