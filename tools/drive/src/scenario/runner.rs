//! Scenarios x seeds on worker threads, one run per thread at a time
//! (each traces on its own thread), then one table, a trace per run and a
//! summary: `summary.txt`, `summary.jsonl` (a line per run, what `cargo
//! xtask ab` compares) and `result.json`, the same runs in the shared
//! verification schema (apex-evidence: a check per run with its seed,
//! inputs, assertions, the trace's SHA-256 and the command that reruns
//! it; `cargo xtask report out/scenario` reads it), also bundled with the
//! traces and the uncommitted changes in `out/evidence/scenario-<id>`.

use apex_evidence::{Artifact, Assertion, Check, Metric, Provenance, Report, Status, shell_join};
use super::{COMMON, Params, Run, Scenario, run};
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

/// What to run and where its traces go.
#[derive(Debug, Clone)]
pub struct Batch {
    pub scenarios: Vec<&'static Scenario>,
    /// Seeds to run each with.
    pub seeds: Vec<u64>,
    /// Worker threads.
    pub jobs: usize,
    /// `--set` (key, value).
    pub set: Vec<(String, f64)>,
    /// Where the traces go: a directory (`<dir>/<name>/<seed>.trace`), or
    /// for a single run a file.
    pub trace: Option<PathBuf>,
    /// The data directory.
    pub data: PathBuf,
    /// Specs run from files given by path (`--file`), for the rerun command.
    pub files: Vec<PathBuf>,
    /// A fault put into car 0 of every run (`--inject KIND@STEP`, APE-334).
    pub inject: Option<apex_vehicle::invariants::Inject>,
}

/// Every `--set` key one of `scenarios` takes (else an error naming the
/// keys there are).
pub fn check_set(scenarios: &[&'static Scenario], set: &[(String, f64)]) -> Result<(), String> {
    for (k, _) in set {
        let taken = COMMON.iter().any(|c| c.0 == k) || scenarios.iter().any(|s| s.params.iter().any(|p| p.key == k));
        if !taken {
            let mut keys: Vec<&str> = scenarios.iter().flat_map(|s| s.params.iter().map(|p| p.key)).collect();
            keys.sort_unstable();
            keys.dedup();
            keys.extend(COMMON.iter().map(|c| c.0));
            return Err(format!("--set {k}: no scenario run here takes it (keys: {})", keys.join(", ")));
        }
    }
    Ok(())
}

/// Run `batch`: print the table, write the traces and the summary;
/// whether every run passed.
pub fn run_batch(batch: &Batch) -> Result<bool, String> {
    check_set(&batch.scenarios, &batch.set)?;
    let jobs: Vec<(&'static Scenario, u64)> = batch.scenarios.iter().flat_map(|&s| batch.seeds.iter().map(move |&k| (s, k))).collect();
    let workers = batch.jobs.clamp(1, jobs.len().max(1));
    // The robot measures its car once (a minute's simulated driving): before
    // the workers, rather than in each.
    if let Ok(def) = apex_vehicle::CarDefinition::load(&batch.data, super::CAR) {
        crate::autopilot::CarFeel::of(&def);
    }
    println!("{} runs ({} scenarios x {} seeds) on {workers} threads", jobs.len(), batch.scenarios.len(), batch.seeds.len());
    let wall = Instant::now();
    let next = Arc::new(AtomicUsize::new(0));
    let results: Arc<Mutex<Vec<Option<Run>>>> = Arc::new(Mutex::new((0..jobs.len()).map(|_| None).collect()));
    let jobs = Arc::new(jobs);
    let threads: Vec<_> = (0..workers)
        .map(|w| {
            let (next, results, jobs, set, data, inject) = (Arc::clone(&next), Arc::clone(&results), Arc::clone(&jobs), batch.set.clone(), batch.data.clone(), batch.inject);
            std::thread::Builder::new()
                .name(format!("scenario {w}"))
                .stack_size(16 << 20)
                .spawn(move || {
                    loop {
                        let i = next.fetch_add(1, Ordering::Relaxed);
                        let Some(&(scenario, seed)) = jobs.get(i) else { break };
                        let mut params = Params::of(scenario, &set);
                        params.inject = inject;
                        let r = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| run(scenario, seed, params.clone(), &data))).unwrap_or_else(|p| {
                            let what = p.downcast_ref::<String>().cloned().or_else(|| p.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_default();
                            Run { error: Some(format!("panicked: {what}")), ..empty(scenario, seed, params) }
                        });
                        eprintln!("  {:<18} seed {:<3} {}  ({:.1} s simulated in {:.1} s)", scenario.name, seed, verdict(&r), r.t, r.wall);
                        if let Ok(mut all) = results.lock() {
                            all[i] = Some(r);
                        }
                    }
                })
                .expect("a scenario thread")
        })
        .collect();
    for t in threads {
        let _ = t.join();
    }
    let wall = wall.elapsed().as_secs_f64();
    let runs: Vec<Run> = Arc::try_unwrap(results).map_err(|_| "results still shared")?.into_inner().map_err(|e| e.to_string())?.into_iter().flatten().collect();
    let table = table(&runs);
    println!("\n{table}");
    let failures = failures(&runs);
    if !failures.is_empty() {
        println!("{failures}");
    }
    let simulated: f64 = runs.iter().map(|r| r.t).sum();
    let cpu: f64 = runs.iter().map(|r| r.wall).sum();
    let line = format!("{} runs, {} passed; {simulated:.0} s simulated, {cpu:.1} s of runs in {wall:.1} s on {workers} threads", runs.len(), runs.iter().filter(|r| r.passed()).count());
    println!("{line}");
    let started_utc = apex_evidence::utc(std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs().saturating_sub(wall as u64)));
    let out = write_files(batch, &runs, &format!("{table}\n{failures}\n{line}\n"), &started_utc, wall)?;
    println!("traces: {}", out.display());
    Ok(runs.iter().all(Run::passed))
}

fn empty(scenario: &'static Scenario, seed: u64, params: Params) -> Run {
    Run::new(scenario, seed, params)
}

fn verdict(r: &Run) -> String {
    match &r.error {
        Some(e) => format!("ERROR {e}"),
        None if r.passed() => "pass".into(),
        None => format!("FAIL ({})", r.verdicts.iter().filter(|v| !v.1).map(|v| v.0).collect::<Vec<_>>().join(", ")),
    }
}

/// The comparison table: one row a run.
pub fn table(runs: &[Run]) -> String {
    let mut rows = vec![["scenario".to_string(), "seed".into(), "result".into(), "checks".into(), "sim s".into(), "wall s".into(), "contacts".into(), "max N s".into(), "set".into(), "key numbers".into()]];
    for r in runs {
        let ok = r.verdicts.iter().filter(|v| v.1).count();
        rows.push([
            r.scenario.name.to_string(),
            r.seed.to_string(),
            if r.error.is_some() { "ERROR".into() } else if r.passed() { "pass".into() } else { "FAIL".into() },
            format!("{ok}/{}", r.verdicts.len()),
            format!("{:.1}", r.t),
            format!("{:.1}", r.wall),
            r.contacts().len().to_string(),
            format!("{:.0}", r.max_impulse()),
            r.params.changed(),
            r.error.clone().unwrap_or_else(|| (r.scenario.numbers)(r)),
        ]);
    }
    let widths: Vec<usize> = (0..10).map(|c| rows.iter().map(|r| r[c].chars().count()).max().unwrap_or(0)).collect();
    let mut s = String::new();
    for (i, r) in rows.iter().enumerate() {
        let cells: Vec<String> = r.iter().enumerate().map(|(c, x)| if c == 9 { x.clone() } else { format!("{x:<w$}", w = widths[c]) }).collect();
        let _ = writeln!(s, "{}", cells.join("  ").trim_end());
        if i == 0 {
            let _ = writeln!(s, "{}", "-".repeat(widths[..9].iter().sum::<usize>() + 2 * 9 + 11));
        }
    }
    s
}

/// The failed checks, one line each.
fn failures(runs: &[Run]) -> String {
    let mut s = String::new();
    for r in runs {
        for (name, ok, what) in &r.verdicts {
            if !ok {
                let _ = writeln!(s, "FAIL {} seed {}: {name}: {what}", r.scenario.name, r.seed);
            }
        }
    }
    s
}

/// A run's trace: a header (`#` lines: the scenario, its parameters, the
/// cars), an event a line, then the checks.
pub fn trace_text(r: &Run) -> String {
    let mut s = String::new();
    let _ = writeln!(s, "# scenario {} seed {} on {}: {}", r.scenario.name, r.seed, r.scenario.track, r.scenario.about);
    match r.scenario.spec {
        // A spec's numbers are its file's: name it and its hash.
        Some(l) => {
            let _ = writeln!(s, "# spec {} sha256 {}{}", l.file, l.sha256, if r.params.set.is_empty() { String::new() } else { format!(" (set: {})", r.params.changed()) });
        }
        None => {
            let params: Vec<String> = r.scenario.params.iter().map(|p| format!("{}={}", p.key, r.params.get(p.key))).collect();
            let _ = writeln!(s, "# params {}{}", params.join(" "), if r.params.set.is_empty() { String::new() } else { format!(" (set: {})", r.params.changed()) });
        }
    }
    for line in &r.roster {
        let _ = writeln!(s, "# {line}");
    }
    let _ = writeln!(s, "#     time car  event           details");
    for e in &r.events {
        let _ = writeln!(s, "{e}");
    }
    // No wall time here (it is in summary.jsonl and result.json): the
    // same run gives the same trace to the byte, so its SHA-256 in an
    // evidence bundle can be checked against a rerun.
    let _ = writeln!(s, "# end at {:.3} s simulated: {}", r.t, verdict(r));
    for (k, c) in r.cars.iter().enumerate() {
        let _ = writeln!(s, "#   c{k} #{}: s={:.1} m, {:.2} m across, {:.1} m/s, covered {:.0} m, upright {}, on track {}, marshal {}", c.number, c.at.s, c.at.offset, c.speed, c.progress, c.upright, c.on_track, c.rescues);
    }
    for (name, ok, what) in &r.verdicts {
        let _ = writeln!(s, "# check {}: {name}: {what}", if *ok { "pass" } else { "FAIL" });
    }
    if let Some(i) = r.params.inject {
        let _ = writeln!(s, "# fault injected: {i} (--inject)");
    }
    s
}

/// A JSON string.
fn json(s: &str) -> String {
    let mut o = String::with_capacity(s.len() + 2);
    o.push('"');
    for c in s.chars() {
        match c {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            '\n' => o.push_str("\\n"),
            c if (c as u32) < 0x20 => o.push_str(&format!("\\u{:04x}", c as u32)),
            c => o.push(c),
        }
    }
    o.push('"');
    o
}

/// One JSON line per run for the summary.
fn json_line(r: &Run, trace: &Path) -> String {
    let checks: Vec<String> = r.verdicts.iter().map(|(n, ok, w)| format!("{{\"name\":{},\"pass\":{ok},\"detail\":{}}}", json(n), json(w))).collect();
    let set: Vec<String> = r.params.set.iter().map(|k| format!("{}:{}", json(k), r.params.get(k))).collect();
    let marks: Vec<String> = r.marks.iter().map(|(t, m)| format!("{}:{t:.3}", json(m))).collect();
    // A spec's assertions' numbers (`cargo xtask ab` compares each).
    let metrics: Vec<String> = r.metrics.iter().filter_map(|m| m.value.map(|v| format!("{}:{}", json(&format!("{} [{}]", m.name, m.unit)), v))).collect();
    format!(
        "{{\"scenario\":{},\"seed\":{},\"result\":{},\"sim_s\":{:.3},\"wall_s\":{:.3},\"contacts\":{},\"max_impulse\":{:.1},\"set\":{{{}}},\"marks\":{{{}}},\"metrics\":{{{}}},\"numbers\":{},\"checks\":[{}],\"error\":{},\"trace\":{}}}",
        json(r.scenario.name),
        r.seed,
        json(if r.error.is_some() { "error" } else if r.passed() { "pass" } else { "fail" }),
        r.t,
        r.wall,
        r.contacts().len(),
        r.max_impulse(),
        set.join(","),
        marks.join(","),
        metrics.join(","),
        json(&if r.error.is_some() { String::new() } else { (r.scenario.numbers)(r) }),
        checks.join(","),
        r.error.as_deref().map_or("null".into(), json),
        json(&trace.display().to_string().replace('\\', "/"))
    )
}

/// Each run's trace and the summary (table, and a JSON line a run);
/// where they went.
fn write_files(batch: &Batch, runs: &[Run], table: &str, started_utc: &str, wall: f64) -> Result<PathBuf, String> {
    let single = runs.len() == 1;
    let root = match &batch.trace {
        // One run and a file name: the trace there, the summary beside it.
        Some(p) if single && p.extension().is_some() => p.parent().map_or_else(|| PathBuf::from("."), Path::to_path_buf),
        Some(p) => p.clone(),
        None => super::default_out(),
    };
    let mut lines = Vec::new();
    let mut checks = Vec::new();
    for r in runs {
        let path = match &batch.trace {
            Some(p) if single && p.extension().is_some() => p.clone(),
            _ => root.join(r.scenario.name).join(format!("{}.trace", r.seed)),
        };
        if let Some(dir) = path.parent() {
            fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        }
        fs::write(&path, trace_text(r)).map_err(|e| format!("{}: {e}", path.display()))?;
        // A spec's telemetry beside its trace, 100 rows a second.
        let csv = match &r.telemetry {
            Some(t) => {
                let csv = path.with_extension("csv");
                fs::write(&csv, t.csv(CSV_HZ)).map_err(|e| format!("{}: {e}", csv.display()))?;
                Some(csv)
            }
            None => None,
        };
        // Where it went wrong, short (APE-335).
        let min = match &r.min_trace {
            Some(m) => {
                let p = path.with_extension("min.trace");
                fs::write(&p, m).map_err(|e| format!("{}: {e}", p.display()))?;
                Some(p)
            }
            None => None,
        };
        lines.push(json_line(r, &path));
        let mut c = check(r, &path, csv.as_deref());
        if let Some(p) = min {
            let mut a = Artifact::new("trace", &p);
            a.hash_in_place(Path::new("."));
            c.evidence.insert(0, a);
        }
        if from_file(batch, r.scenario) {
            let set: Vec<(String, f64)> = r.params.set.iter().map(|k| (k.clone(), r.params.get(k))).collect();
            let mut args = vec!["--file".to_string(), r.scenario.spec.map_or(String::new(), |l| l.file.clone()), "--seed".into(), r.seed.to_string()];
            args.extend(set_args(&set));
            if let Some(i) = r.params.inject {
                args.extend(["--inject".into(), i.to_string()]);
            }
            c.rerun = Some(command(&args));
        }
        checks.push(c);
    }
    fs::create_dir_all(&root).map_err(|e| format!("{}: {e}", root.display()))?;
    fs::write(root.join("summary.txt"), table).map_err(|e| e.to_string())?;
    fs::write(root.join("summary.jsonl"), lines.join("\n") + "\n").map_err(|e| e.to_string())?;
    let config = serde_json::json!({ "scenarios": batch.scenarios.iter().map(|s| s.name).collect::<Vec<_>>(), "seeds": batch.seeds, "jobs": batch.jobs, "set": batch.set.iter().map(|(k, v)| (k.clone(), serde_json::json!(v))).collect::<serde_json::Map<_, _>>() });
    let mut report = Report::new("drive scenario", batch_command(batch), started_utc.to_string(), (wall * 10.0).round() / 10.0, config, Provenance::collect("main"), checks);
    // An evidence bundle too (out/evidence/scenario-...): the traces, the
    // table and the uncommitted changes, by hash.
    for c in &mut report.checks {
        c.evidence.push(Artifact::new("summary", root.join("summary.txt")));
    }
    match apex_evidence::bundle::write(&mut report, Path::new("."), Path::new("out/evidence"), "scenario", apex_evidence::bundle::keep()) {
        Ok((_, dir)) => println!("evidence: {}", apex_evidence::slash(&dir)),
        Err(e) => eprintln!("evidence: not bundled: {e}"),
    }
    fs::write(root.join("result.json"), report.to_json()).map_err(|e| e.to_string())?;
    Ok(root)
}

/// Telemetry rows a second in a spec run's CSV.
const CSV_HZ: f64 = 100.0;

/// `cargo run` of `drive scenario NAMES ARGS` from the workspace root.
fn command<S: AsRef<str>>(args: &[S]) -> String {
    let mut all: Vec<String> = ["cargo", "run", "--release", "-p", "apex-drive", "--", "scenario"].iter().map(|s| s.to_string()).collect();
    all.extend(args.iter().map(|a| a.as_ref().to_string()));
    shell_join(&all)
}

/// `--set K=V` for each of `set`.
fn set_args(set: &[(String, f64)]) -> Vec<String> {
    set.iter().flat_map(|(k, v)| ["--set".to_string(), format!("{k}={v}")]).collect()
}

/// The command that runs `batch` again.
fn batch_command(batch: &Batch) -> String {
    let named: Vec<&str> = batch.scenarios.iter().filter(|s| !from_file(batch, s)).map(|s| s.name).collect();
    let mut a = Vec::new();
    if !named.is_empty() {
        a.push(named.join(","));
    }
    for f in &batch.files {
        a.extend(["--file".to_string(), apex_evidence::slash(f)]);
    }
    match batch.seeds.as_slice() {
        [1] => {}
        [k] => a.extend(["--seed".into(), k.to_string()]),
        s if s.iter().copied().eq(1..=s.len() as u64) => a.extend(["--seeds".into(), s.len().to_string()]),
        s => a.extend(["--seed".into(), s.iter().map(u64::to_string).collect::<Vec<_>>().join(",")]),
    }
    a.extend(set_args(&batch.set));
    if let Some(i) = batch.inject {
        a.extend(["--inject".into(), i.to_string()]);
    }
    if let Some(t) = &batch.trace {
        a.extend(["--trace".into(), apex_evidence::slash(t)]);
    }
    command(&a)
}

/// Whether `s` was given as `--file`.
fn from_file(batch: &Batch, s: &Scenario) -> bool {
    s.spec.is_some_and(|l| batch.files.iter().any(|f| apex_evidence::slash(f) == l.file))
}

/// A run as a check in the shared schema: its seed, parameters, checks as
/// assertions (a spec's as metrics judged against their sourced bands),
/// the trace and telemetry (hashed) and the command that reruns just it.
fn check(r: &Run, trace: &Path, csv: Option<&Path>) -> Check {
    let mut c = Check::new(format!("scenario.{}.seed-{}", r.scenario.name, r.seed));
    c.seed = Some(r.seed);
    c.seconds = Some((r.wall * 100.0).round() / 100.0);
    let set: Vec<(String, f64)> = r.params.set.iter().map(|k| (k.clone(), r.params.get(k))).collect();
    let set_map = set.iter().map(|(k, v)| (k.clone(), serde_json::json!(v))).collect::<serde_json::Map<_, _>>();
    c.inputs = match r.scenario.spec {
        Some(l) => serde_json::json!({ "track": l.spec.track, "car": l.spec.car, "spec": l.file, "spec_sha256": l.sha256, "set": set_map }),
        None => serde_json::json!({ "track": r.scenario.track, "car": super::CAR, "set": set_map }),
    };
    c.assertions = r.verdicts.iter().map(|(n, ok, what)| Assertion { name: n.to_string(), pass: *ok, detail: what.clone() }).collect();
    c.metrics = vec![Metric::info("simulated", Some(r.t), "s"), Metric::info("contacts", Some(r.contacts().len() as f64), "count"), Metric::info("max_impulse", Some(r.max_impulse()), "N s")];
    c.metrics.extend(r.metrics.iter().cloned());
    let mut t = Artifact::new("trace", trace);
    t.hash_in_place(Path::new("."));
    c.evidence = vec![t];
    if let Some(csv) = csv {
        let mut a = Artifact::new("csv", csv);
        a.hash_in_place(Path::new("."));
        c.evidence.push(a);
    }
    c.summary = r.error.clone().unwrap_or_else(|| (r.scenario.numbers)(r));
    let failed: Vec<String> = r.verdicts.iter().filter(|v| !v.1).map(|(n, _, w)| format!("{n}: {w}")).collect();
    c.failure = r.error.clone().or_else(|| (!failed.is_empty()).then(|| failed.join("\n")));
    let mut args = vec![r.scenario.name.to_string(), "--seed".into(), r.seed.to_string()];
    args.extend(set_args(&set));
    if let Some(i) = r.params.inject {
        args.extend(["--inject".into(), i.to_string()]);
    }
    c.rerun = Some(command(&args));
    if let Some(b) = &r.breach {
        c.details["invariant"] = serde_json::json!({ "car": b.car, "invariant": b.invariant, "t": b.t, "step": b.step, "detail": b.detail, "state": b.state });
    }
    c.details = serde_json::json!({ "marks": r.marks.iter().map(|(t, m)| serde_json::json!({ "mark": m, "t": t })).collect::<Vec<_>>() });
    c.settle(r.error.is_some() || !r.passed());
    debug_assert!(c.status != Status::NeedsReview);
    c
}

/// `drive scenario list`: every scenario (in code, then the specs in
/// `data`), its checks, parameters and seeds; the spec format's channels.
pub fn list_text(data: &Path) -> String {
    let mut s = String::new();
    for sc in super::list::ALL.iter() {
        let _ = writeln!(s, "{} ({}): {}", sc.name, sc.track, sc.about);
        let _ = writeln!(s, "    seeds: {}", sc.seeds);
        for c in sc.checks {
            let _ = writeln!(s, "    check: {}", c.name);
        }
        for p in sc.params {
            let _ = writeln!(s, "    --set {}={} : {}", p.key, p.default, p.about);
        }
    }
    let _ = writeln!(s, "every scenario also takes:");
    for (k, about) in COMMON {
        let _ = writeln!(s, "    --set {k}=X : {about}");
    }
    let _ = writeln!(s, "\nspecs ({}/{}/*.toml, docs/SCENARIOS.md; `long`: the suite = \"long\" ones):", data.display(), super::spec::DIR);
    match super::spec::all(data) {
        Ok(specs) => {
            for sc in specs {
                if let Some(l) = sc.spec {
                    s += &super::spec::list_lines(sc, l);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(s, "    not read: {e}");
        }
    }
    let _ = writeln!(s, "a spec's channels (assertions, conditions):");
    for (name, unit, about) in super::spec::CHANNELS {
        let _ = writeln!(s, "    {name}{}: {about}", if unit.is_empty() { String::new() } else { format!(" [{unit}]") });
    }
    s
}
