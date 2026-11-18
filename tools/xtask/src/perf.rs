//! The performance gate of `cargo xtask verify --perf`: the bench's and
//! the perf previews' numbers against this machine's baseline.
//!
//! Baselines live in data/perf/baseline.toml, one per machine (GPU, CPU
//! and its threads: timings only compare on the same hardware) and
//! track. The file is checked in, not under out/: every worktree on the
//! machine then gates against the same numbers, and a new baseline shows
//! in review like any other change. The gate reads it as approved on
//! `main` (refs.rs, APE-332), never the branch's copy. `--save-baseline`
//! writes this run's numbers over the machine's entry in the working
//! tree: the run then needs review, and the numbers judge later runs only
//! once approved and merged to main. No approved baseline for the
//! machine and track, or a metric without one, needs review too.
//!
//! Timing is noisy (other agents share the machine), so the perf
//! preview runs several times and its medians count, and each metric's
//! tolerance (below, [`spec`]) is wider than the spread measured between
//! runs on an unchanged tree, with an absolute floor for the small ones.
//!
//! The spread, three `--only bench,perf` runs on an unchanged tree
//! (RTX 5070 Ti, other agents building and rendering alongside), as
//! (max - min) / median of the three runs' numbers:
//!
//! - perf previews (medians of 3; then with 12 cars, one since APE-386):
//!   fps 0.1 % (vsync-capped at
//!   240), GPU frame mean 0.3 % and p99 0.3 %, `set_torque -> write` p99
//!   0.9 %, input -> force p99 0.9 %, physics busy p50 1.4 % but p99 50 %
//!   (71 to 108 us; one run's 479), render thread p50 16 %, no underruns
//! - bench (one run per preset, then 24 cars, triple screens): GPU frame mean
//!   up to 1.1 %, p99 up to 4.5 %, passes up to 4 % (smaller ones less
//!   than 0.01 ms apart), `set_torque -> write` p99 up to 15 %; fps 5 to
//!   29 % (the cold first run), input -> force p99 up to 106 %
//!
//! So the tolerances are those asked for (FFB p99 +15 %, GPU +10 %, fps
//! -10 %) where the spread allows, wider where it does not (GPU frame p99
//! +15 %, the bench's FFB p99 +25 %, render thread p50 +30 %), and the
//! physics p99 only catches a doubling; its p50 (+15 %) catches the rest.
//!
//! APE-320 added what the CPU asks of the GPU and the physics step by
//! phase. Their spread over three runs (2026-11-18, one car):
//!
//! - bench, per preset: draws, shadow draws, triangles and upload bytes
//!   per frame 0.0-0.1 % (the robot's path is the same each run: low
//!   1269 draws, 509 into the shadow map, 4.21 M triangles, 182 kB),
//!   render thread p99 1.6-4.8 %
//! - perf previews: physics busy p50 8.5 % that day (42.6 to 46.4 us);
//!   the step's phases per step much less: step p50 0.0 %, p99 3.6 %,
//!   each phase's p50 0-2.5 % (percentiles fall in ~3 % buckets,
//!   `apex_core::phase`); 1 steady allocation (the robot's learning at
//!   the line)
//!
//! So draws, shadow draws and triangles get +1 %, uploads +5 %, the
//! render thread p99 +15 %, each phase's p50 and the step's +15 % (at
//! least 1 and 5 us), the step's p99 +30 % (at least 20 us), and steady
//! allocations at most 5 more: a step that allocates makes thousands.
//!
//! APE-401 added the render thread's allocations in a steady frame (after
//! the first second, screenshot and video frames apart; `FrameMeter` in
//! tools/drive/src/app/step_meter.rs), in the perf previews and each bench
//! preset: 0 in every run since APE-326 (2,643 preview frames; 1,680 per
//! preset), 34 in the first second. At most 5 more, like the physics
//! step's: a frame that allocates makes thousands.

use apex_evidence::provenance::cpu_name;
use apex_evidence::{Metric, Source, SourceKind, Status, Threshold};
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::fs;
use std::process::Command;
use super::refs::Approved;
use super::{Options, Outcome, round, xtask_rerun};

/// `drive bench` for the gate: the three presets under one sky [s each].
pub(crate) const BENCH_SECONDS: &str = "8";
/// The perf preview: this long [s] (one car, practice only since
/// APE-386; it ran with a 12-car field before).
pub(crate) const PERF_SECONDS: &str = "12";

const BASELINE_PATH: &str = "data/perf/baseline.toml";

/// What the perf steps measured: each perf preview's summary and the
/// bench's.
#[derive(Debug, Default)]
pub(crate) struct Runs {
    pub(crate) previews: Vec<Value>,
    pub(crate) bench: Option<Value>,
}

impl Runs {
    pub(crate) fn is_empty(&self) -> bool {
        self.previews.is_empty() && self.bench.is_none()
    }

    /// The machine: the GPU the runs rendered on, the CPU and its
    /// threads.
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

    /// Every metric: its median over the runs and the runs' values.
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

/// A run's gated numbers: a perf preview's, or a bench run's. The bench
/// runs once per preset, cold for the first, on triple
/// screens and no sound: its GPU times hold to a few per cent, its
/// `set_torque -> write` p99 to 15 %, but its fps (vsync-capped, 171 to
/// 240 cold), input -> force p99 (3.3 to 7.0 ms) and physics loop (p99
/// 200 to 700 us) do not, so only the perf previews' medians gate those.
pub(crate) fn run_metrics(r: &Value, bench: bool) -> Vec<(String, f64)> {
    let mut out = Vec::new();
    let mut add = |k: &str, v: &Value| {
        if let Some(x) = v.as_f64() {
            out.push((k.to_string(), x));
        }
    };
    add("gpu_frame_mean_ms", &r["gpu_ms"]["frame_mean"]);
    add("gpu_frame_p99_ms", &r["gpu_ms"]["frame_p99"]);
    add("set_torque_to_write_p99_ms", &r["latency_ms"]["set_torque_to_write"]["p99"]);
    if bench {
        if let Some(p) = r["gpu_ms"]["passes"].as_object() {
            for (name, v) in p {
                add(&format!("gpu_{name}_ms"), v);
            }
        }
        // What the CPU asks of the GPU (APE-320): a scenery change that
        // doubles the draws fails here before the GPU time moves.
        add("draws", &r["draws"]);
        add("shadow_draws", &r["shadow_draws"]);
        add("triangles_m", &r["triangles_m"]);
        add("upload_kb", &r["upload_kb"]);
        add("cpu_render_p99_ms", &r["cpu_render_p99_ms"]);
        // Triple screens and two mirrors: the per-view lists the preview's
        // one screen does not reach (APE-401).
        add("render_steady_allocations", &r["render_allocations"]["steady"]["allocations"]);
    } else {
        add("fps", &r["fps"]);
        add("input_to_force_write_p99_ms", &r["latency_ms"]["input_to_force_write"]["p99"]);
        add("physics_busy_p50_us", &r["physics_busy_us"]["p50"]);
        add("physics_busy_p99_us", &r["physics_busy_us"]["p99"]);
        add("cpu_render_p50_ms", &r["cpu_render_p50_ms"]);
        add("audio_underruns", &r["audio_underruns"]);
        // The physics step by phase (APE-318), and what a settled step
        // allocates.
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

/// The physics step's phases the gate reads (`apex_core::phase`).
const PHASES: [&str; 10] = ["car", "surface", "tires", "drivetrain", "barriers", "robot", "marshal", "sound", "telemetry", "other"];

/// Which way a metric gets worse.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Worse {
    Up,
    Down,
}

/// A metric's tolerance: worse by more than `share` of the baseline, and
/// by more than `floor` (its unit), fails.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Spec {
    pub(crate) worse: Worse,
    pub(crate) share: f64,
    pub(crate) floor: f64,
    unit: &'static str,
}

/// The tolerance for metric `name`: about twice the spread measured
/// between runs on an unchanged tree (the module's header).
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
        // Swings by half between medians: only a gross spike fails.
        "physics_busy_p99_us" => s(Worse::Up, 1.0, 50.0, "us"),
        "cpu_render_p50_ms" => s(Worse::Up, 0.30, 0.1, "ms"),
        "audio_underruns" => s(Worse::Up, 0.0, 2.0, ""),
        // APE-320, from the spread measured (the module's header).
        // Draws, triangles and uploads follow the robot's path, the same
        // each run to 0.1 %: a tight band.
        "draws" | "shadow_draws" => s(Worse::Up, 0.01, 2.0, ""),
        "triangles_m" => s(Worse::Up, 0.01, 0.01, "M"),
        "upload_kb" => s(Worse::Up, 0.05, 2.0, "kB"),
        "cpu_render_p99_ms" => s(Worse::Up, 0.15, 0.05, "ms"),
        // A step's phases, per step rather than per loop: steadier than
        // the busy time (2.5 % against 8.5 %).
        "physics_step_p50_us" => s(Worse::Up, 0.15, 5.0, "us"),
        "physics_step_p99_us" => s(Worse::Up, 0.30, 20.0, "us"),
        // One at the line per lap is the robot's learning; a step that
        // allocates makes thousands.
        "physics_steady_allocations" => s(Worse::Up, 0.0, 5.0, ""),
        // 0 after the first second (APE-326); a frame that allocates
        // makes ~2,000 in a bench preset and ~2,600 in a perf preview.
        "render_steady_allocations" => s(Worse::Up, 0.0, 5.0, ""),
        p if p.starts_with("physics_") && p.ends_with("_p50_us") => s(Worse::Up, 0.15, 1.0, "us"),
        // A GPU pass's mean: small numbers, so an absolute floor.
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

/// The perf step's line: the medians that matter most.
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
    /// When and at which commit it was saved.
    saved: String,
    commit: String,
    pub(crate) metrics: BTreeMap<String, f64>,
}

/// The working tree's baselines (what `--save-baseline` writes into).
fn load() -> BaselineFile {
    fs::read_to_string(BASELINE_PATH).ok().and_then(|s| toml::from_str(&s).ok()).unwrap_or_default()
}

/// The baselines in a baseline file's text.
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

/// One metric against the baseline.
#[derive(Debug)]
struct Comparison {
    name: String,
    baseline: Option<f64>,
    now: Option<f64>,
    /// This run's values (one per perf preview).
    samples: Vec<f64>,
    limit: Option<f64>,
    spec: Spec,
    /// None: not judged (no baseline for it).
    pass: Option<bool>,
}

impl Comparison {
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
            (Some(false), _) => "FAIL",
            (None, _) => "new",
        };
        format!("{:<40} {:>9} -> {:>9} {:<3} {:>8}  (limit {:>9}, {allowed})  {verdict}", self.name, num(self.baseline), num(self.now), self.spec.unit, change, num(self.limit))
    }
}

/// The gate's verdict.
#[derive(Debug)]
pub(crate) struct Gate {
    machine: String,
    track: String,
    baseline: Option<Baseline>,
    comparisons: Vec<Comparison>,
    /// Saved as the new baseline (`--save-baseline`), or why not.
    saved: Option<Result<(), String>>,
    /// The commit the baseline was read at.
    approved_at: Option<String>,
}

pub(crate) fn gate(runs: &Runs, save_baseline: bool, approved: &Approved) -> Gate {
    let machine = runs.machine();
    let track = runs.track();
    let mut file = load();
    // Judged against the baseline as approved on main, not the branch's.
    let baseline = approved.text(BASELINE_PATH).and_then(|t| parse_baselines(&t)).unwrap_or_default().into_iter().find(|b| b.machine == machine && b.track == track);
    let metrics = runs.metrics();
    // Only the steps that ran are judged.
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
                (Some(_), None) => Some(false),
                (Some(l), Some(n)) => Some(if spec.worse == Worse::Up { n <= l } else { n >= l }),
                (None, _) => None,
            };
            Comparison { name, baseline: base, now, samples, limit, spec, pass }
        })
        .collect();
    let saved = save_baseline.then(|| {
        let commit = Command::new("git").args(["rev-parse", "--short", "HEAD"]).output().ok().map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string()).unwrap_or_default();
        let mine = file.baseline.iter().find(|b| b.machine == machine && b.track == track).cloned();
        let mut entry = mine.or_else(|| baseline.clone()).unwrap_or(Baseline { machine: machine.clone(), track: track.clone(), saved: String::new(), commit: String::new(), metrics: BTreeMap::new() });
        // The steps that ran replace their numbers; the others' stay.
        entry.metrics.retain(|k, _| !ran(k));
        entry.metrics.extend(metrics.iter().map(|(k, v)| (k.clone(), round(median(v), 4))));
        entry.saved = today();
        entry.commit = commit;
        file.baseline.retain(|b| !(b.machine == machine && b.track == track));
        file.baseline.push(entry);
        save(&file)
    });
    Gate { machine, track, baseline, comparisons, saved, approved_at: approved.commit.clone() }
}

/// Today's date (UTC), YYYY-MM-DD.
pub(crate) fn today() -> String {
    let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
    // Days to civil date (Howard Hinnant's algorithm).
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
        self.comparisons.iter().filter(|c| c.pass == Some(false)).collect()
    }

    /// Each comparison as a metric: its median, the limit the baseline and
    /// tolerance give, and where they come from.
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
                let status = c.pass.map(|p| if p { Status::Pass } else { Status::Fail });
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
        // A saved baseline is not judged against: it needs review instead.
        let pass = if self.saved.is_some() { !saved_failed } else { failing.is_empty() };
        let at = self.approved_at.as_deref().map_or("-", |c| &c[..c.len().min(10)]);
        let mut review = Vec::new();
        if self.approved_at.is_none() {
            review.push("no approved references (not a git checkout, or no `main`): the timings are not judged".to_string());
        } else if self.baseline.is_none() {
            review.push(format!("no approved baseline for {} / {} in {BASELINE_PATH} at {at} (main): the timings are not judged. To set one: `cargo xtask verify --perf --save-baseline` on a branch of its own, commit only {BASELINE_PATH}, and have it approved when it lands", self.machine, self.track));
        }
        let new: Vec<&str> = self.comparisons.iter().filter(|c| c.pass.is_none() && c.now.is_some()).map(|c| c.name.as_str()).collect();
        if self.baseline.is_some() && !new.is_empty() {
            review.push(format!("{} metrics have no approved baseline: {}", new.len(), new.join(", ")));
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
            numbers: json!({ "judged": judged, "failing": failing.len(), "machine": self.machine, "track": self.track }),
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
            "metrics": self.comparisons.iter().map(|c| json!({
                "name": c.name,
                "baseline": c.baseline,
                "now": c.now.map(|x| round(x, 4)),
                "samples": c.samples.iter().map(|&x| round(x, 4)).collect::<Vec<_>>(),
                "change_pct": c.change().map(|x| round(x, 1)),
                "limit": c.limit.map(|x| round(x, 4)),
                "pass": c.pass,
            })).collect::<Vec<_>>(),
        })
    }

    pub(crate) fn print(&self) {
        let base = self.baseline.as_ref().map_or("none".into(), |b| format!("saved {} at {}", b.saved, b.commit));
        println!("\nperf gate: {}, {}; baseline {base}", self.machine, self.track);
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

    /// The bench's draws and CPU time and the previews' physics phases
    /// are read and gated (APE-320).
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
        // Draws are deterministic for the camera path: a tight band.
        let d = spec("bench.high.draws");
        assert!(d.worse == Worse::Up && d.share <= 0.05);
        assert_eq!(spec("perf.physics_marshal_p50_us").unit, "us");
        let a = spec("perf.physics_steady_allocations");
        assert_eq!((a.share, a.floor), (0.0, 5.0));
    }

    /// The render thread's steady-frame allocations are read from the
    /// perf previews and each bench preset, and a frame that allocates
    /// fails against a baseline of 0 (APE-401).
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
