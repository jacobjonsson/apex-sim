use apex_evidence::provenance::cpu_name;
use apex_evidence::{Metric, Source, SourceKind, Status, Threshold};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::fs;
use std::process::Command;
use super::refs::Approved;
use super::{Options, Outcome, round, xtask_rerun};

pub(crate) const BENCH_SECONDS: &str = "8";
pub(crate) const PERF_SECONDS: &str = "12";

const BASELINE_PATH: &str = "data/perf/baseline.toml";

#[derive(Debug, Default)]
pub(crate) struct Runs {
    pub(crate) previews: Vec<Value>,
    pub(crate) bench: Option<Value>,
}

impl Runs {
    pub(crate) fn is_empty(&self) -> bool {
        self.previews.is_empty() && self.bench.is_none()
    }

    fn machine(&self) -> String {
        let adapter = self
            .previews
            .iter()
            .map(|d| &d["preview"]["adapter"])
            .chain(self.bench.iter().flat_map(|b| b["runs"].as_array().into_iter().flatten().map(|r| &r["adapter"])))
            .find_map(Value::as_str)
            .unwrap_or("unknown GPU");
        let threads = std::thread::available_parallelism().map_or(0, usize::from);
        format!("{adapter} / {} ({threads} threads)", cpu_name())
    }

    fn track(&self) -> String {
        self.previews.iter().chain(self.bench.iter()).find_map(|d| d["track"].as_str()).unwrap_or("none").to_string()
    }

    fn each_run(&self) -> Vec<(String, &Value)> {
        let previews = self.previews.iter().map(|d| ("perf".to_string(), &d["preview"]));
        let bench = self.bench.as_ref().and_then(|b| b["runs"].as_array()).into_iter().flatten().map(|r| (format!("bench.{}", r["quality"].as_str().unwrap_or("?")), r));
        previews.chain(bench).collect()
    }

    fn worst(&self, key: &str) -> BTreeMap<String, f64> {
        let mut worst: BTreeMap<String, f64> = BTreeMap::new();
        for (group, r) in self.each_run() {
            if let Some(x) = r[key].as_f64() {
                let e = worst.entry(group).or_insert(x);
                *e = e.max(x);
            }
        }
        worst
    }

    pub(crate) fn other_processes_cpu(&self) -> BTreeMap<String, f64> {
        self.worst("other_processes_cpu")
    }

    pub(crate) fn render_off_cpu(&self) -> BTreeMap<String, f64> {
        self.worst("cpu_render_off_cpu_p99_ms")
    }

    pub(crate) fn metrics(&self) -> BTreeMap<String, Vec<f64>> {
        let mut m: BTreeMap<String, Vec<f64>> = BTreeMap::new();
        for d in &self.previews {
            for (k, v) in run_metrics(&d["preview"], false) {
                m.entry(format!("perf.{k}")).or_default().push(v);
            }
        }
        if let Some(runs) = self.bench.as_ref().and_then(|b| b["runs"].as_array()) {
            for r in runs {
                let q = r["quality"].as_str().unwrap_or("?");
                for (k, v) in run_metrics(r, true) {
                    m.entry(format!("bench.{q}.{k}")).or_default().push(v);
                }
            }
        }
        m
    }
}

pub(crate) fn run_metrics(r: &Value, bench: bool) -> Vec<(String, f64)> {
    let mut out = Vec::new();
    let mut add = |k: &str, v: &Value| {
        if let Some(x) = v.as_f64() {
            out.push((k.to_string(), x));
        }
    };
    add("gpu_frame_mean_ms", &r["gpu_ms"]["frame_mean"]);
    add("cpu_probe_ms", &r["cpu_probe_ms"]);
    add("gpu_frame_p99_ms", &r["gpu_ms"]["frame_p99"]);
    add("set_torque_to_write_p99_ms", &r["latency_ms"]["set_torque_to_write"]["p99"]);
    if bench {
        if let Some(p) = r["gpu_ms"]["passes"].as_object() {
            for (name, v) in p {
                add(&format!("gpu_{name}_ms"), v);
            }
        }
        add("draws", &r["draws"]);
        add("shadow_draws", &r["shadow_draws"]);
        add("triangles_m", &r["triangles_m"]);
        add("upload_kb", &r["upload_kb"]);
        add("cpu_render_p99_ms", &r["cpu_render_p99_ms"]);
        add("render_steady_allocations", &r["render_allocations"]["steady"]["allocations"]);
    } else {
        add("fps", &r["fps"]);
        add("input_to_force_write_p99_ms", &r["latency_ms"]["input_to_force_write"]["p99"]);
        add("physics_busy_p50_us", &r["physics_busy_us"]["p50"]);
        add("physics_busy_p99_us", &r["physics_busy_us"]["p99"]);
        add("cpu_render_p50_ms", &r["cpu_render_p50_ms"]);
        add("audio_underruns", &r["audio_underruns"]);
        let phases = &r["physics_phases_us"];
        add("physics_step_p50_us", &phases["step"]["p50"]);
        add("physics_step_p99_us", &phases["step"]["p99"]);
        for phase in PHASES {
            add(&format!("physics_{phase}_p50_us"), &phases["phases"][phase]["p50"]);
        }
        add("physics_steady_allocations", &r["physics_allocations"]["steady"]["allocations"]);
        add("render_steady_allocations", &r["render_allocations"]["steady"]["allocations"]);
    }
    out
}

pub(crate) const BUSY_SHARE: f64 = 0.15;
pub(crate) const OFF_CPU_MS: f64 = 0.15;
pub(crate) const PROBE_SLOWER: f64 = 0.03;

fn machine_state(name: &str) -> bool {
    name.ends_with(".cpu_probe_ms")
}

fn run_group(name: &str) -> &str {
    name.rfind('.').map_or(name, |i| &name[..i])
}

fn counted(name: &str) -> bool {
    let last = name.rsplit('.').next().unwrap_or(name);
    matches!(last, "draws" | "shadow_draws" | "triangles_m" | "upload_kb") || last.ends_with("_allocations")
}

const PHASES: [&str; 10] = ["car", "surface", "tires", "drivetrain", "barriers", "robot", "marshal", "sound", "telemetry", "other"];

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Worse {
    Up,
    Down,
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct Spec {
    pub(crate) worse: Worse,
    pub(crate) share: f64,
    pub(crate) floor: f64,
    unit: &'static str,
}

pub(crate) fn spec(name: &str) -> Spec {
    let s = |worse, share, floor, unit| Spec { worse, share, floor, unit };
    let bench = name.starts_with("bench.");
    let last = name.rsplit('.').next().unwrap_or(name);
    match last {
        "fps" => s(Worse::Down, 0.10, 0.0, "fps"),
        "gpu_frame_mean_ms" => s(Worse::Up, 0.10, 0.03, "ms"),
        "gpu_frame_p99_ms" => s(Worse::Up, 0.15, 0.05, "ms"),
        "set_torque_to_write_p99_ms" if bench => s(Worse::Up, 0.25, 0.2, "ms"),
        "set_torque_to_write_p99_ms" | "input_to_force_write_p99_ms" => s(Worse::Up, 0.15, 0.1, "ms"),
        "physics_busy_p50_us" => s(Worse::Up, 0.15, 5.0, "us"),
        "physics_busy_p99_us" => s(Worse::Up, 1.0, 50.0, "us"),
        "cpu_render_p50_ms" => s(Worse::Up, 0.30, 0.1, "ms"),
        "audio_underruns" => s(Worse::Up, 0.0, 2.0, ""),
        "draws" | "shadow_draws" => s(Worse::Up, 0.01, 2.0, ""),
        "triangles_m" => s(Worse::Up, 0.01, 0.01, "M"),
        "upload_kb" => s(Worse::Up, 0.05, 2.0, "kB"),
        "cpu_render_p99_ms" => s(Worse::Up, 0.15, 0.05, "ms"),
        "physics_step_p50_us" => s(Worse::Up, 0.15, 5.0, "us"),
        "physics_step_p99_us" => s(Worse::Up, 0.30, 20.0, "us"),
        "physics_steady_allocations" => s(Worse::Up, 0.0, 5.0, ""),
        "render_steady_allocations" => s(Worse::Up, 0.0, 5.0, ""),
        p if p.starts_with("physics_") && p.ends_with("_p50_us") => s(Worse::Up, 0.15, 1.0, "us"),
        _ => s(Worse::Up, 0.10, 0.03, "ms"),
    }
}

pub(crate) fn median(v: &[f64]) -> f64 {
    let mut v = v.to_vec();
    v.sort_by(f64::total_cmp);
    match v.len() {
        0 => f64::NAN,
        n if n % 2 == 1 => v[n / 2],
        n => 0.5 * (v[n / 2 - 1] + v[n / 2]),
    }
}

pub(crate) fn median_line(runs: &[Value]) -> Option<String> {
    if runs.is_empty() {
        return None;
    }
    let m = |k: &str| median(&runs.iter().filter_map(|r| r[k].as_f64()).collect::<Vec<_>>());
    Some(format!(
        "median {:.0} fps, set_torque->write p99 {:.2} ms, input->force p99 {:.2} ms, physics p99 {:.0} us, underruns {:.0}",
        m("fps"),
        m("set_torque_to_write_p99_ms"),
        m("input_to_force_write_p99_ms"),
        m("physics_busy_p99_us"),
        m("audio_underruns")
    ))
}

#[derive(Debug, Default, Serialize, Deserialize)]
struct BaselineFile {
    #[serde(default)]
    baseline: Vec<Baseline>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub(crate) struct Baseline {
    pub(crate) machine: String,
    pub(crate) track: String,
    saved: String,
    commit: String,
    pub(crate) metrics: BTreeMap<String, f64>,
}

fn load() -> BaselineFile {
    fs::read_to_string(BASELINE_PATH).ok().and_then(|s| toml::from_str(&s).ok()).unwrap_or_default()
}

pub(crate) fn parse_baselines(text: &str) -> Option<Vec<Baseline>> {
    toml::from_str::<BaselineFile>(text).ok().map(|f| f.baseline)
}

const HEADER: &str = "# Performance baselines for `cargo xtask verify --perf` (tools/xtask/src/perf.rs):
# one per machine (GPU / CPU) and track, written by
# `cargo xtask verify --perf --save-baseline`. Medians of the perf
# previews (perf.*) and the bench's runs (bench.<preset>.*); times in ms
# unless the name says us.
";

fn save(file: &BaselineFile) -> Result<(), String> {
    if let Some(dir) = std::path::Path::new(BASELINE_PATH).parent() {
        fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    let text = toml::to_string(file).map_err(|e| e.to_string())?;
    fs::write(BASELINE_PATH, format!("{HEADER}\n{text}")).map_err(|e| e.to_string())
}

#[derive(Debug)]
struct Comparison {
    name: String,
    baseline: Option<f64>,
    now: Option<f64>,
    samples: Vec<f64>,
    limit: Option<f64>,
    spec: Spec,
    pass: Option<bool>,
    excuse: Option<String>,
}

impl Comparison {
    fn machine_busy(&self) -> bool {
        self.excuse.is_some() && !counted(&self.name)
    }

    fn over_on_a_busy_machine(&self) -> bool {
        self.pass == Some(false) && self.now.is_some() && self.machine_busy()
    }

    fn change(&self) -> Option<f64> {
        match (self.baseline, self.now) {
            (Some(b), Some(n)) if b != 0.0 => Some((n - b) / b * 100.0),
            _ => None,
        }
    }

    fn text(&self) -> String {
        let num = |x: Option<f64>| x.map_or("-".into(), |x| if x.abs() >= 100.0 { format!("{x:.1}") } else { format!("{x:.3}") });
        let change = self.change().map_or("".into(), |c| format!("{c:+.1} %"));
        let allowed = match self.spec.worse {
            Worse::Up if self.spec.share > 0.0 => format!("+{:.0} %", self.spec.share * 100.0),
            Worse::Down => format!("-{:.0} %", self.spec.share * 100.0),
            Worse::Up => format!("+{}", self.spec.floor),
        };
        let verdict = match (self.pass, self.now) {
            (_, None) => "MISSING",
            (Some(true), _) => "OK",
            (Some(false), _) if self.machine_busy() => "BUSY",
            (Some(false), _) => "FAIL",
            (None, _) if machine_state(&self.name) => "state",
            (None, _) => "new",
        };
        format!("{:<40} {:>9} -> {:>9} {:<3} {:>8}  (limit {:>9}, {allowed})  {verdict}", self.name, num(self.baseline), num(self.now), self.spec.unit, change, num(self.limit))
    }
}

#[derive(Debug)]
pub(crate) struct Gate {
    machine: String,
    track: String,
    baseline: Option<Baseline>,
    comparisons: Vec<Comparison>,
    saved: Option<Result<(), String>>,
    approved_at: Option<String>,
    busy: BTreeMap<String, f64>,
    excuses: BTreeMap<String, String>,
}

fn excuses(runs: &Runs, metrics: &BTreeMap<String, Vec<f64>>, baseline: Option<&Baseline>) -> BTreeMap<String, String> {
    let mut why: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for (group, share) in runs.other_processes_cpu().into_iter().filter(|(_, b)| *b > BUSY_SHARE) {
        why.entry(group).or_default().push(format!("other processes used {:.0} % of the CPU (over {:.0} %)", share * 100.0, BUSY_SHARE * 100.0));
    }
    for (group, ms) in runs.render_off_cpu().into_iter().filter(|(_, ms)| *ms > OFF_CPU_MS) {
        why.entry(group).or_default().push(format!("the render thread was off the CPU (preempted) {ms:.3} ms at p99 (over {OFF_CPU_MS} ms)"));
    }
    for (name, samples) in metrics.iter().filter(|(n, _)| machine_state(n)) {
        let now = samples.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        if let Some(base) = baseline.and_then(|b| b.metrics.get(name)).copied()
            && base > 0.0
            && now > base * (1.0 + PROBE_SLOWER)
        {
            why.entry(run_group(name).to_string()).or_default().push(format!(
                "the CPU ran {:.0} % slower than when the baseline was saved (probe {base:.3} -> {now:.3} ms, over {:.0} %)",
                (now / base - 1.0) * 100.0,
                PROBE_SLOWER * 100.0
            ));
        }
    }
    why.into_iter().map(|(g, w)| (g, w.join("; "))).collect()
}

pub(crate) fn gate(runs: &Runs, save_baseline: bool, approved: &Approved) -> Gate {
    let machine = runs.machine();
    let track = runs.track();
    let mut file = load();
    let baseline = approved.text(BASELINE_PATH).and_then(|t| parse_baselines(&t)).unwrap_or_default().into_iter().find(|b| b.machine == machine && b.track == track);
    let metrics = runs.metrics();
    let busy = runs.other_processes_cpu();
    let excuses = excuses(runs, &metrics, baseline.as_ref());
    let ran = |name: &str| (name.starts_with("perf.") && !runs.previews.is_empty()) || (name.starts_with("bench.") && runs.bench.is_some());
    let mut names: Vec<String> = metrics.keys().cloned().collect();
    if let Some(b) = &baseline {
        names.extend(b.metrics.keys().filter(|k| ran(k) && !metrics.contains_key(*k)).cloned());
    }
    let comparisons = names
        .into_iter()
        .map(|name| {
            let spec = spec(&name);
            let samples = metrics.get(&name).cloned().unwrap_or_default();
            let now = (!samples.is_empty()).then(|| median(&samples));
            let base = baseline.as_ref().and_then(|b| b.metrics.get(&name).copied());
            let limit = base.map(|b| {
                let slack = (b.abs() * spec.share).max(spec.floor);
                if spec.worse == Worse::Up { b + slack } else { b - slack }
            });
            let pass = match (limit, now) {
                _ if machine_state(&name) => None,
                (Some(_), None) => Some(false),
                (Some(l), Some(n)) => Some(if spec.worse == Worse::Up { n <= l } else { n >= l }),
                (None, _) => None,
            };
            let excuse = excuses.get(run_group(&name)).cloned();
            Comparison { name, baseline: base, now, samples, limit, spec, pass, excuse }
        })
        .collect();
    let saved = save_baseline.then(|| {
        let commit = Command::new("git").args(["rev-parse", "--short", "HEAD"]).output().ok().map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string()).unwrap_or_default();
        let mine = file.baseline.iter().find(|b| b.machine == machine && b.track == track).cloned();
        let mut entry = mine.or_else(|| baseline.clone()).unwrap_or(Baseline { machine: machine.clone(), track: track.clone(), saved: String::new(), commit: String::new(), metrics: BTreeMap::new() });
        entry.metrics.retain(|k, _| !ran(k));
        entry.metrics.extend(metrics.iter().map(|(k, v)| (k.clone(), round(median(v), 4))));
        entry.saved = today();
        entry.commit = commit;
        file.baseline.retain(|b| !(b.machine == machine && b.track == track));
        file.baseline.push(entry);
        save(&file)
    });
    Gate { machine, track, baseline, comparisons, saved, approved_at: approved.commit.clone(), busy, excuses }
}

pub(crate) fn today() -> String {
    let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
    let z = (secs / 86_400) as i64 + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + i64::from(m <= 2);
    format!("{y:04}-{m:02}-{d:02}")
}

impl Gate {
    fn failing(&self) -> Vec<&Comparison> {
        self.comparisons.iter().filter(|c| c.pass == Some(false) && !c.over_on_a_busy_machine()).collect()
    }

    fn excused(&self) -> Vec<&Comparison> {
        self.comparisons.iter().filter(|c| c.over_on_a_busy_machine()).collect()
    }

    fn busy_groups(&self) -> Vec<String> {
        self.excuses.iter().map(|(g, why)| format!("{g}: {why}")).collect()
    }

    fn metrics(&self) -> Vec<Metric> {
        let reference = format!("{BASELINE_PATH}#{} / {}", self.machine, self.track);
        self.comparisons
            .iter()
            .map(|c| {
                let base = c.baseline.map_or("-".into(), |b| b.to_string());
                let tolerance = match c.spec.worse {
                    Worse::Up => format!("baseline {base} +{:.0} % (at least +{}), tolerance tools/xtask/src/perf.rs#spec", c.spec.share * 100.0, c.spec.floor),
                    Worse::Down => format!("baseline {base} -{:.0} %, tolerance tools/xtask/src/perf.rs#spec", c.spec.share * 100.0),
                };
                let source = Source::new(SourceKind::Baseline, reference.clone()).at(self.approved_at.clone()).note(tolerance);
                let threshold = c.limit.map(|l| if c.spec.worse == Worse::Up { Threshold::at_most(round(l, 4), source) } else { Threshold::at_least(round(l, 4), source) });
                let status = c.pass.map(|p| match p {
                    true => Status::Pass,
                    false if c.over_on_a_busy_machine() => Status::NeedsReview,
                    false => Status::Fail,
                });
                let unit = if c.spec.unit.is_empty() { "count" } else { c.spec.unit };
                Metric { name: c.name.clone(), value: c.now.map(|x| round(x, 4)), unit: unit.into(), threshold, status }
            })
            .collect()
    }

    pub(crate) fn outcome(&self, o: &Options) -> Outcome {
        let failing = self.failing();
        let judged = self.comparisons.iter().filter(|c| c.pass.is_some()).count();
        let saved_failed = matches!(&self.saved, Some(Err(_)));
        let line = match (&self.saved, &self.baseline) {
            (Some(Ok(())), _) => format!("baseline saved: {} metrics to {BASELINE_PATH}", self.comparisons.len()),
            (Some(Err(e)), _) => format!("could not save the baseline: {e}"),
            (None, None) => "no approved baseline for this machine and track: not judged".into(),
            (None, Some(_)) if failing.is_empty() => format!("{judged} metrics within tolerance"),
            (None, Some(_)) => format!("{} of {judged} metrics over tolerance: {}", failing.len(), failing.iter().map(|c| c.name.as_str()).collect::<Vec<_>>().join(", ")),
        };
        let pass = if self.saved.is_some() { !saved_failed } else { failing.is_empty() };
        let at = self.approved_at.as_deref().map_or("-", |c| &c[..c.len().min(10)]);
        let mut review = Vec::new();
        if self.approved_at.is_none() {
            review.push("no approved references (not a git checkout, or no `main`): the timings are not judged".to_string());
        } else if self.baseline.is_none() {
            review.push(format!("no approved baseline for {} / {} in {BASELINE_PATH} at {at} (main): the timings are not judged. To set one: `cargo xtask verify --perf --save-baseline` on a branch of its own, commit only {BASELINE_PATH}, and have it approved when it lands", self.machine, self.track));
        }
        let new: Vec<&str> = self.comparisons.iter().filter(|c| c.pass.is_none() && c.now.is_some() && !machine_state(&c.name)).map(|c| c.name.as_str()).collect();
        if self.baseline.is_some() && !new.is_empty() {
            review.push(format!("{} metrics have no approved baseline: {}", new.len(), new.join(", ")));
        }
        let excused = self.excused();
        if !excused.is_empty() {
            review.push(format!(
                "the machine was not in its quiet state ({}): {} timings over tolerance are not judged: {}. Rerun `cargo xtask verify --only bench,perf --perf` with nothing else running",
                self.busy_groups().join("; "),
                excused.len(),
                excused.iter().map(|c| c.name.as_str()).collect::<Vec<_>>().join(", ")
            ));
        }
        if matches!(self.saved, Some(Ok(()))) && !self.busy_groups().is_empty() {
            review.push(format!("the baseline was saved while the machine was not quiet ({}): save it again with nothing else running", self.busy_groups().join("; ")));
        }
        if matches!(self.saved, Some(Ok(()))) {
            review.push(format!("this run wrote its numbers to {BASELINE_PATH} in the working tree: a person approves them; they judge later runs once merged to main"));
        }
        let failure = (!pass).then(|| {
            let mut text = format!("slower than the baseline ({}, {}):\n", self.machine, self.track);
            for c in &failing {
                text += &format!("  {}\n", c.text());
            }
            if let Some(Err(e)) = &self.saved {
                text += &format!("could not save the baseline: {e}\n");
            }
            text
        });
        Outcome {
            name: "perf-gate",
            pass,
            numbers: json!({ "judged": judged, "failing": failing.len(), "busy_not_judged": excused.len(), "other_processes_cpu": self.busy, "not_quiet": self.excuses, "machine": self.machine, "track": self.track }),
            line,
            log: BASELINE_PATH.into(),
            failure,
            metrics: self.metrics(),
            rerun: Some(xtask_rerun(&["bench", "perf"], o)),
            inputs: json!({ "machine": self.machine, "track": self.track, "approved_at": self.approved_at }),
            review,
            ..Outcome::default()
        }
    }

    pub(crate) fn json(&self) -> Value {
        json!({
            "machine": self.machine,
            "track": self.track,
            "baseline_file": BASELINE_PATH,
            "approved_at": self.approved_at,
            "baseline_saved": self.baseline.as_ref().map(|b| format!("{} at {}", b.saved, b.commit)),
            "saved_now": self.saved.as_ref().map(|s| s.is_ok()),
            "other_processes_cpu": self.busy,
            "busy_share": BUSY_SHARE,
            "off_cpu_ms": OFF_CPU_MS,
            "probe_slower": PROBE_SLOWER,
            "not_quiet": self.excuses,
            "metrics": self.comparisons.iter().map(|c| json!({
                "name": c.name,
                "baseline": c.baseline,
                "now": c.now.map(|x| round(x, 4)),
                "samples": c.samples.iter().map(|&x| round(x, 4)).collect::<Vec<_>>(),
                "change_pct": c.change().map(|x| round(x, 1)),
                "limit": c.limit.map(|x| round(x, 4)),
                "pass": c.pass,
                "busy": c.over_on_a_busy_machine(),
            })).collect::<Vec<_>>(),
        })
    }

    pub(crate) fn print(&self) {
        let base = self.baseline.as_ref().map_or("none".into(), |b| format!("saved {} at {}", b.saved, b.commit));
        println!("\nperf gate: {}, {}; baseline {base}", self.machine, self.track);
        if !self.busy.is_empty() {
            let shares: Vec<String> = self.busy.iter().map(|(g, b)| format!("{g} {:.1} %", b * 100.0)).collect();
            println!("  other processes' CPU during the runs: {} (over {:.0} % a timing over tolerance needs review, not a fail)", shares.join(", "), BUSY_SHARE * 100.0);
        }
        for (group, why) in &self.excuses {
            println!("  not quiet: {group}: {why}");
        }
        println!("  {:<40} {:>9}    {:>9} {:<3} {:>8}", "metric", "baseline", "now", "", "change");
        for c in &self.comparisons {
            println!("  {}", c.text());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn medians_and_tolerances() {
        assert_eq!(median(&[3.0, 1.0, 2.0]), 2.0);
        assert_eq!(median(&[4.0, 1.0, 2.0, 3.0]), 2.5);
        let s = spec("bench.high.gpu_scene_ms");
        assert_eq!((s.worse, s.floor), (Worse::Up, 0.03));
        assert_eq!(spec("perf.fps").worse, Worse::Down);
    }

    #[test]
    fn draws_cpu_and_physics_phases_are_gated() {
        let bench = json!({ "draws": 1396.0, "shadow_draws": 310.0, "triangles_m": 5.3, "upload_kb": 7.5, "cpu_render_p99_ms": 0.8, "gpu_ms": { "passes": {} } });
        let m: BTreeMap<String, f64> = run_metrics(&bench, true).into_iter().collect();
        for k in ["draws", "shadow_draws", "triangles_m", "upload_kb", "cpu_render_p99_ms"] {
            assert!(m.contains_key(k), "{k}");
        }
        let phase = json!({ "p50": 7.0, "p99": 12.0 });
        let preview = json!({
            "physics_phases_us": { "step": { "p50": 50.0, "p99": 100.0 }, "phases": { "car": phase, "surface": phase } },
            "physics_allocations": { "steady": { "allocations": 1 } },
        });
        let m: BTreeMap<String, f64> = run_metrics(&preview, false).into_iter().collect();
        assert_eq!((m["physics_step_p50_us"], m["physics_car_p50_us"], m["physics_steady_allocations"]), (50.0, 7.0, 1.0));
        assert!(!m.contains_key("physics_tires_p50_us"), "a phase the run did not report is not made up");
        let d = spec("bench.high.draws");
        assert!(d.worse == Worse::Up && d.share <= 0.05);
        assert_eq!(spec("perf.physics_marshal_p50_us").unit, "us");
        let a = spec("perf.physics_steady_allocations");
        assert_eq!((a.share, a.floor), (0.0, 5.0));
    }

    #[test]
    fn render_steady_allocations_are_gated() {
        let frames = |steady: u64| json!({ "render_allocations": { "warmup": { "allocations": 34 }, "steady": { "allocations": steady }, "shots": { "allocations": 900 } } });
        for bench in [false, true] {
            let m: BTreeMap<String, f64> = run_metrics(&frames(0), bench).into_iter().collect();
            assert_eq!(m.get("render_steady_allocations"), Some(&0.0), "bench {bench}: only the steady frames count");
        }
        let preview = |steady| json!({ "preview": frames(steady) });
        let runs = Runs { previews: vec![preview(0), preview(2600), preview(0)], bench: Some(json!({ "runs": [ { "quality": "low", "render_allocations": { "steady": { "allocations": 0 } } } ] })) };
        let m = runs.metrics();
        assert_eq!(median(&m["perf.render_steady_allocations"]), 0.0, "the median of three: one run's spike alone does not fail");
        assert_eq!(m["bench.low.render_steady_allocations"], vec![0.0]);
        for name in ["perf.render_steady_allocations", "bench.high.render_steady_allocations"] {
            let s = spec(name);
            assert_eq!((s.worse, s.share, s.floor), (Worse::Up, 0.0, 5.0), "{name}");
        }
    }

    #[test]
    fn a_timing_over_tolerance_on_a_busy_machine_needs_review_not_a_fail() {
        let run = |quality: &str, share: f64, p99: f64| json!({ "quality": quality, "other_processes_cpu": share, "cpu_render_p99_ms": p99, "draws": 1500.0, "gpu_ms": { "passes": {} } });
        let runs = Runs { previews: vec![], bench: Some(json!({ "runs": [run("low", 0.02, 0.85), run("high", 0.35, 0.85)] })) };
        assert_eq!(runs.other_processes_cpu(), BTreeMap::from([("bench.high".to_string(), 0.35), ("bench.low".to_string(), 0.02)]));
        let base = BTreeMap::from([("bench.low.cpu_render_p99_ms".to_string(), 0.70), ("bench.high.cpu_render_p99_ms".to_string(), 0.70), ("bench.high.draws".to_string(), 1400.0), ("bench.low.draws".to_string(), 1500.0)]);
        let busy = runs.other_processes_cpu();
        let comparisons = runs
            .metrics()
            .into_iter()
            .map(|(name, samples)| {
                let spec = spec(&name);
                let b = base[&name];
                let limit = b + (b * spec.share).max(spec.floor);
                let now = median(&samples);
                let excuse = busy.get(run_group(&name)).filter(|b| **b > BUSY_SHARE).map(|b| format!("other processes used {:.0} % of the CPU", b * 100.0));
                Comparison { name, baseline: Some(b), now: Some(now), samples, limit: Some(limit), spec, pass: Some(now <= limit), excuse }
            })
            .collect();
        let excuses = BTreeMap::from([("bench.high".to_string(), "other processes used 35 % of the CPU".to_string())]);
        let gate = Gate { machine: "m".into(), track: "t".into(), baseline: Some(Baseline { machine: "m".into(), track: "t".into(), saved: String::new(), commit: String::new(), metrics: base }), comparisons, saved: None, approved_at: Some("abc".into()), busy, excuses };
        let failing: Vec<&str> = gate.failing().iter().map(|c| c.name.as_str()).collect();
        assert_eq!(failing, ["bench.high.draws", "bench.low.cpu_render_p99_ms"], "a count is judged however busy; a quiet run's timing is judged");
        let excused: Vec<&str> = gate.excused().iter().map(|c| c.name.as_str()).collect();
        assert_eq!(excused, ["bench.high.cpu_render_p99_ms"]);
        let status = |n: &str| gate.metrics().into_iter().find(|m| m.name == n).and_then(|m| m.status);
        assert_eq!(status("bench.high.cpu_render_p99_ms"), Some(Status::NeedsReview));
        assert_eq!(status("bench.low.cpu_render_p99_ms"), Some(Status::Fail));
        let o = gate.outcome(&Options::default());
        assert!(!o.pass);
        assert!(o.review.iter().any(|r| r.contains("bench.high: other processes used 35 %") && r.contains("bench.high.cpu_render_p99_ms")), "{:?}", o.review);
    }

    #[test]
    fn a_preempted_render_thread_or_a_slow_cpu_is_not_a_quiet_machine() {
        let run = |quality: &str, off_cpu: f64, probe: f64| {
            json!({ "quality": quality, "other_processes_cpu": 0.09, "cpu_render_p99_ms": 0.9, "cpu_render_off_cpu_p99_ms": off_cpu, "cpu_probe_ms": probe, "gpu_ms": { "passes": {} } })
        };
        let runs = Runs { previews: vec![], bench: Some(json!({ "runs": [run("low", 0.01, 0.536), run("medium", 0.40, 0.536), run("high", 0.01, 0.600)] })) };
        let metrics = runs.metrics();
        assert_eq!(metrics["bench.high.cpu_probe_ms"], vec![0.6]);
        let baseline = Baseline {
            machine: "m".into(),
            track: "t".into(),
            saved: String::new(),
            commit: String::new(),
            metrics: BTreeMap::from([("bench.low.cpu_probe_ms".into(), 0.535), ("bench.medium.cpu_probe_ms".into(), 0.535), ("bench.high.cpu_probe_ms".into(), 0.535)]),
        };
        let why = excuses(&runs, &metrics, Some(&baseline));
        assert!(!why.contains_key("bench.low"), "quiet: {why:?}");
        assert!(why["bench.medium"].contains("off the CPU"), "{why:?}");
        assert!(why["bench.high"].contains("12 % slower"), "{why:?}");
        assert!(!excuses(&runs, &metrics, None).contains_key("bench.high"), "no probe in the baseline: the probe judges nothing");
        assert!(machine_state("bench.high.cpu_probe_ms") && !machine_state("bench.high.cpu_render_p99_ms"));
    }

    #[test]
    fn a_baseline_file_round_trips() {
        let file = BaselineFile {
            baseline: vec![Baseline { machine: "GPU / CPU (16 threads)".into(), track: "zandvoort".into(), saved: "2026-11-16".into(), commit: "abc".into(), metrics: BTreeMap::from([("perf.fps".into(), 120.5), ("bench.high.gpu_scene_ms".into(), 0.4)]) }],
        };
        let text = toml::to_string(&file).unwrap();
        let back: BaselineFile = toml::from_str(&format!("{HEADER}\n{text}")).unwrap();
        assert_eq!(back.baseline[0].metrics["bench.high.gpu_scene_ms"], 0.4);
        assert!(today().starts_with("20"));
    }
}
