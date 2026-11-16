//! Scenarios x seeds on worker threads, one run per thread at a time
//! (each traces on its own thread), then one table, a trace per run and a
//! summary.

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
            let (next, results, jobs, set, data) = (Arc::clone(&next), Arc::clone(&results), Arc::clone(&jobs), batch.set.clone(), batch.data.clone());
            std::thread::Builder::new()
                .name(format!("scenario {w}"))
                .stack_size(16 << 20)
                .spawn(move || {
                    loop {
                        let i = next.fetch_add(1, Ordering::Relaxed);
                        let Some(&(scenario, seed)) = jobs.get(i) else { break };
                        let params = Params::of(scenario, &set);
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
    let out = write_files(batch, &runs, &format!("{table}\n{failures}\n{line}\n"))?;
    println!("traces: {}", out.display());
    Ok(runs.iter().all(Run::passed))
}

fn empty(scenario: &'static Scenario, seed: u64, params: Params) -> Run {
    Run { scenario, seed, params, t: 0.0, wall: 0.0, events: Vec::new(), marks: Vec::new(), values: Vec::new(), passes: Vec::new(), cars: Vec::new(), roster: Vec::new(), verdicts: Vec::new(), error: None }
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
    let params: Vec<String> = r.scenario.params.iter().map(|p| format!("{}={}", p.key, r.params.get(p.key))).collect();
    let _ = writeln!(s, "# params {}{}", params.join(" "), if r.params.set.is_empty() { String::new() } else { format!(" (set: {})", r.params.changed()) });
    for line in &r.roster {
        let _ = writeln!(s, "# {line}");
    }
    let _ = writeln!(s, "#     time car  event           details");
    for e in &r.events {
        let _ = writeln!(s, "{e}");
    }
    let _ = writeln!(s, "# end at {:.3} s simulated ({:.2} s wall): {}", r.t, r.wall, verdict(r));
    for (k, c) in r.cars.iter().enumerate() {
        let _ = writeln!(s, "#   c{k} #{}: s={:.1} m, {:.2} m across, {:.1} m/s, covered {:.0} m, upright {}, on track {}, marshal {}", c.number, c.at.s, c.at.offset, c.speed, c.progress, c.upright, c.on_track, c.rescues);
    }
    for (name, ok, what) in &r.verdicts {
        let _ = writeln!(s, "# check {}: {name}: {what}", if *ok { "pass" } else { "FAIL" });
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
    format!(
        "{{\"scenario\":{},\"seed\":{},\"result\":{},\"sim_s\":{:.3},\"wall_s\":{:.3},\"contacts\":{},\"max_impulse\":{:.1},\"set\":{{{}}},\"marks\":{{{}}},\"numbers\":{},\"checks\":[{}],\"error\":{},\"trace\":{}}}",
        json(r.scenario.name),
        r.seed,
        json(if r.error.is_some() { "error" } else if r.passed() { "pass" } else { "fail" }),
        r.t,
        r.wall,
        r.contacts().len(),
        r.max_impulse(),
        set.join(","),
        marks.join(","),
        json(&if r.error.is_some() { String::new() } else { (r.scenario.numbers)(r) }),
        checks.join(","),
        r.error.as_deref().map_or("null".into(), json),
        json(&trace.display().to_string().replace('\\', "/"))
    )
}

/// Each run's trace and the summary (table, and a JSON line a run);
/// where they went.
fn write_files(batch: &Batch, runs: &[Run], table: &str) -> Result<PathBuf, String> {
    let single = runs.len() == 1;
    let root = match &batch.trace {
        // One run and a file name: the trace there, the summary beside it.
        Some(p) if single && p.extension().is_some() => p.parent().map_or_else(|| PathBuf::from("."), Path::to_path_buf),
        Some(p) => p.clone(),
        None => super::default_out(),
    };
    let mut lines = Vec::new();
    for r in runs {
        let path = match &batch.trace {
            Some(p) if single && p.extension().is_some() => p.clone(),
            _ => root.join(r.scenario.name).join(format!("{}.trace", r.seed)),
        };
        if let Some(dir) = path.parent() {
            fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        }
        fs::write(&path, trace_text(r)).map_err(|e| format!("{}: {e}", path.display()))?;
        lines.push(json_line(r, &path));
    }
    fs::create_dir_all(&root).map_err(|e| format!("{}: {e}", root.display()))?;
    fs::write(root.join("summary.txt"), table).map_err(|e| e.to_string())?;
    fs::write(root.join("summary.jsonl"), lines.join("\n") + "\n").map_err(|e| e.to_string())?;
    Ok(root)
}

/// `drive scenario list`: every scenario, its checks, parameters and
/// seeds.
pub fn list_text() -> String {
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
    s
}
