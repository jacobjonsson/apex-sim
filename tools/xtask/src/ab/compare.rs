//! The A/B's numbers: each run's metrics on the base and on the working
//! tree, compared row by row, and the table they go out as.
//!
//! A metric is judged by its class: [`Class::Exact`] (lap and sector
//! times, scenario checks, the rigs' printed numbers: deterministic, so
//! any change is flagged), [`Class::Timing`] (fps, GPU, FFB, physics:
//! flagged beyond the perf gate's noise tolerance, `perf::spec`) or
//! [`Class::Info`] (shown, never flagged).

use crate::perf::{self, Worse};
use serde_json::{Value, json};
use std::collections::HashMap;

/// How a metric is judged.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Class {
    /// Deterministic: any change is flagged.
    Exact,
    /// Timing: flagged beyond the perf gate's tolerance for it.
    Timing,
    /// Shown, never flagged.
    Info,
}

impl Class {
    fn name(self) -> &'static str {
        match self {
            Self::Exact => "exact",
            Self::Timing => "timing",
            Self::Info => "info",
        }
    }
}

/// A metric's value in one run.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum V {
    Num(f64),
    Text(String),
}

impl V {
    fn num(&self) -> Option<f64> {
        match self {
            Self::Num(x) => Some(*x),
            Self::Text(_) => None,
        }
    }

    fn json(&self) -> Value {
        match self {
            Self::Num(x) if x.is_finite() => json!(x),
            Self::Num(x) => json!(x.to_string()),
            Self::Text(s) => json!(s),
        }
    }
}

/// Which build a value came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Side {
    Base,
    Now,
}

impl Side {
    pub(crate) fn name(self) -> &'static str {
        match self {
            Self::Base => "base",
            Self::Now => "now",
        }
    }
}

/// One metric of a run: its samples on each side (one per repeat).
#[derive(Debug, Clone)]
pub(crate) struct Metric {
    /// Unique within the run.
    pub(crate) name: String,
    /// What the table shows (the name, unless a text line's).
    pub(crate) label: String,
    pub(crate) class: Class,
    /// Shown in the table even when unchanged.
    pub(crate) key: bool,
    pub(crate) base: Vec<V>,
    pub(crate) now: Vec<V>,
}

/// One value for a [`Sheet`]: name, class, key, value.
pub(crate) struct Entry {
    pub(crate) name: String,
    pub(crate) label: Option<String>,
    pub(crate) class: Class,
    pub(crate) key: bool,
    pub(crate) value: V,
}

pub(crate) fn num(name: impl Into<String>, class: Class, key: bool, x: f64) -> Entry {
    Entry { name: name.into(), label: None, class, key, value: V::Num(x) }
}

pub(crate) fn text(name: impl Into<String>, class: Class, key: bool, s: impl Into<String>) -> Entry {
    Entry { name: name.into(), label: None, class, key, value: V::Text(s.into()) }
}

/// A run's metrics, in the order first seen.
#[derive(Debug, Default)]
pub(crate) struct Sheet {
    pub(crate) metrics: Vec<Metric>,
    index: HashMap<String, usize>,
}

impl Sheet {
    pub(crate) fn push(&mut self, side: Side, entries: Vec<Entry>) {
        for e in entries {
            let k = *self.index.entry(e.name.clone()).or_insert_with(|| {
                self.metrics.push(Metric { label: e.label.clone().unwrap_or_else(|| e.name.clone()), name: e.name.clone(), class: e.class, key: e.key, base: Vec::new(), now: Vec::new() });
                self.metrics.len() - 1
            });
            let m = &mut self.metrics[k];
            m.key |= e.key;
            match side {
                Side::Base => m.base.push(e.value),
                Side::Now => m.now.push(e.value),
            }
        }
    }

    pub(crate) fn rows(&self) -> Vec<Row> {
        self.metrics.iter().map(Row::of).collect()
    }
}

/// How a row compares.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Flag {
    Same,
    /// An exact metric changed.
    Changed,
    /// A timing metric moved, within its noise tolerance.
    Noise,
    Better,
    Worse,
    /// Only the base has it.
    Gone,
    /// Only the working tree has it.
    New,
    /// Not judged.
    Info,
}

impl Flag {
    pub(crate) fn flagged(self) -> bool {
        matches!(self, Self::Changed | Self::Better | Self::Worse | Self::Gone | Self::New)
    }

    fn name(self) -> &'static str {
        match self {
            Self::Same => "same",
            Self::Changed => "changed",
            Self::Noise => "noise",
            Self::Better => "better",
            Self::Worse => "worse",
            Self::Gone => "gone",
            Self::New => "new",
            Self::Info => "info",
        }
    }

    fn cell(self) -> &'static str {
        match self {
            Self::Same | Self::Info => "",
            Self::Noise => "noise",
            Self::Changed => "**changed**",
            Self::Better => "**better**",
            Self::Worse => "**worse**",
            Self::Gone => "**gone**",
            Self::New => "**new**",
        }
    }
}

/// A metric compared: each side's median (or its text), spread and the
/// change.
#[derive(Debug, Clone)]
pub(crate) struct Row {
    pub(crate) name: String,
    pub(crate) label: String,
    pub(crate) class: Class,
    pub(crate) key: bool,
    pub(crate) base: Option<V>,
    pub(crate) now: Option<V>,
    /// min, max over the repeats (two or more samples).
    pub(crate) base_spread: Option<(f64, f64)>,
    pub(crate) now_spread: Option<(f64, f64)>,
    pub(crate) samples: (Vec<V>, Vec<V>),
    pub(crate) change: Option<f64>,
    pub(crate) change_pct: Option<f64>,
    /// A timing metric's noise tolerance here (its unit).
    pub(crate) tolerance: Option<f64>,
    pub(crate) flag: Flag,
}

/// The value a side's samples stand for: the median of numbers, else the
/// text (the distinct texts joined when the repeats disagree).
fn typical(samples: &[V]) -> Option<V> {
    if samples.is_empty() {
        return None;
    }
    let nums: Vec<f64> = samples.iter().filter_map(V::num).collect();
    if nums.len() == samples.len() {
        return Some(V::Num(perf::median(&nums)));
    }
    let mut texts: Vec<String> = Vec::new();
    for s in samples {
        let t = match s {
            V::Num(x) => fmt(*x),
            V::Text(t) => t.clone(),
        };
        if !texts.contains(&t) {
            texts.push(t);
        }
    }
    Some(V::Text(texts.join(" / ")))
}

fn spread(samples: &[V]) -> Option<(f64, f64)> {
    let nums: Vec<f64> = samples.iter().filter_map(V::num).collect();
    (nums.len() >= 2).then(|| (nums.iter().copied().fold(f64::INFINITY, f64::min), nums.iter().copied().fold(f64::NEG_INFINITY, f64::max)))
}

impl Row {
    pub(crate) fn of(m: &Metric) -> Self {
        let (base, now) = (typical(&m.base), typical(&m.now));
        let (mut change, mut change_pct, mut tolerance) = (None, None, None);
        let flag = match (&base, &now) {
            (None, None) => Flag::Same,
            (Some(_), None) if m.class == Class::Info => Flag::Info,
            (None, Some(_)) if m.class == Class::Info => Flag::Info,
            (Some(_), None) => Flag::Gone,
            (None, Some(_)) => Flag::New,
            (Some(V::Num(b)), Some(V::Num(n))) => {
                let (b, n) = (*b, *n);
                let same = b == n || (b.is_nan() && n.is_nan());
                if b.is_finite() && n.is_finite() {
                    change = Some(n - b);
                    change_pct = (b != 0.0).then(|| (n - b) / b.abs() * 100.0);
                }
                match m.class {
                    _ if same => Flag::Same,
                    Class::Exact => Flag::Changed,
                    Class::Info => Flag::Info,
                    Class::Timing => {
                        let spec = perf::spec(&m.name);
                        let slack = (b.abs() * spec.share).max(spec.floor);
                        tolerance = Some(slack);
                        let d = n - b;
                        if !d.is_finite() {
                            Flag::Changed
                        } else if d.abs() <= slack {
                            Flag::Noise
                        } else if (d > 0.0) == (spec.worse == Worse::Up) {
                            Flag::Worse
                        } else {
                            Flag::Better
                        }
                    }
                }
            }
            (Some(b), Some(n)) => match m.class {
                _ if b == n => Flag::Same,
                Class::Info => Flag::Info,
                _ => Flag::Changed,
            },
        };
        Self {
            name: m.name.clone(),
            label: m.label.clone(),
            class: m.class,
            key: m.key,
            base_spread: spread(&m.base),
            now_spread: spread(&m.now),
            samples: (m.base.clone(), m.now.clone()),
            base,
            now,
            change,
            change_pct,
            tolerance,
            flag,
        }
    }

    /// Shown in the Markdown table: a key metric, or one that moved.
    pub(crate) fn shown(&self) -> bool {
        self.key || !matches!(self.flag, Flag::Same | Flag::Info)
    }

    pub(crate) fn json(&self) -> Value {
        let spread = |s: Option<(f64, f64)>| s.map(|(a, b)| json!([a, b]));
        json!({
            "metric": self.label,
            "id": (self.name != self.label).then_some(&self.name),
            "class": self.class.name(),
            "key": self.key,
            "base": self.base.as_ref().map(V::json),
            "now": self.now.as_ref().map(V::json),
            "base_spread": spread(self.base_spread),
            "now_spread": spread(self.now_spread),
            "base_samples": (self.samples.0.len() > 1).then(|| self.samples.0.iter().map(V::json).collect::<Vec<_>>()),
            "now_samples": (self.samples.1.len() > 1).then(|| self.samples.1.iter().map(V::json).collect::<Vec<_>>()),
            "change": self.change,
            "change_pct": self.change_pct.map(|p| crate::round(p, 2)),
            "tolerance": self.tolerance,
            "flag": self.flag.name(),
            "flagged": self.flag.flagged(),
        })
    }

    /// The row's cells: metric, base, now, change, flag.
    fn cells(&self) -> [String; 5] {
        let value = |v: &Option<V>, spread: Option<(f64, f64)>, other: &Option<V>| match v {
            None => "-".to_string(),
            Some(V::Text(t)) => t.clone(),
            Some(V::Num(x)) => {
                // Two values that print alike but differ: more digits.
                let precise = matches!(other, Some(V::Num(o)) if o != x && fmt(*o) == fmt(*x));
                let s = if precise { format!("{x:.6}") } else { fmt(*x) };
                match spread {
                    Some((lo, hi)) => format!("{s} ({}..{})", fmt(lo), fmt(hi)),
                    None => s,
                }
            }
        };
        let change = match (self.change, self.change_pct) {
            (Some(0.0), _) => "0".to_string(),
            (Some(d), Some(p)) => format!("{} ({p:+.1} %)", fmt_change(d)),
            (Some(d), None) => fmt_change(d),
            (None, _) if self.flag == Flag::Changed => "changed".into(),
            (None, _) => String::new(),
        };
        let mut flag = self.flag.cell().to_string();
        if let (Some(t), Flag::Noise | Flag::Worse | Flag::Better) = (self.tolerance, self.flag) {
            flag += &format!(" (tol {})", fmt(t));
        }
        [self.label.clone(), value(&self.base, self.base_spread, &self.now), value(&self.now, self.now_spread, &self.base), change, flag]
    }
}

/// A number for the table: whole numbers plain, the rest to about four
/// significant digits.
pub(crate) fn fmt(x: f64) -> String {
    if !x.is_finite() {
        return x.to_string();
    }
    let a = x.abs();
    if x == x.trunc() && a < 1e12 {
        format!("{x:.0}")
    } else if a >= 1000.0 {
        format!("{x:.1}")
    } else if a >= 100.0 {
        format!("{x:.2}")
    } else if a >= 0.1 {
        format!("{x:.3}")
    } else if a >= 0.001 {
        format!("{x:.4}")
    } else {
        format!("{x:.2e}")
    }
}

fn fmt_change(d: f64) -> String {
    let s = fmt(d);
    if d > 0.0 { format!("+{s}") } else { s }
}

/// A Markdown table cell: no pipes or line breaks.
fn cell(s: &str) -> String {
    s.replace('|', "\\|").replace(['\n', '\r'], " ")
}

/// The Markdown table of `rows` (those [`Row::shown`], at most `max`), and
/// how many it left out.
pub(crate) fn table(rows: &[Row], max: usize) -> (String, usize) {
    let mut shown: Vec<&Row> = rows.iter().filter(|r| r.shown()).collect();
    if shown.len() > max {
        // The flagged first, by size of change, then the key ones.
        shown.sort_by(|a, b| {
            let rank = |r: &Row| (!r.flag.flagged(), -(r.change_pct.map_or(f64::INFINITY, f64::abs)));
            let (ra, rb) = (rank(a), rank(b));
            ra.0.cmp(&rb.0).then(ra.1.total_cmp(&rb.1))
        });
        shown.truncate(max);
        // Back in the run's order.
        shown.sort_by_key(|r| rows.iter().position(|x| x.name == r.name).unwrap_or(usize::MAX));
    }
    let left_out = rows.len() - shown.len();
    if shown.is_empty() {
        return (String::new(), left_out);
    }
    let mut s = String::from("| metric | base | now | change | |\n|---|---:|---:|---:|---|\n");
    for r in shown {
        let c = r.cells().map(|c| cell(&c));
        s += &format!("| {} | {} | {} | {} | {} |\n", c[0], c[1], c[2], c[3], c[4]);
    }
    (s, left_out)
}

// --- Numbers from the drive summaries -------------------------------------

/// `drive lap --summary`: lap and sector times, validity, the checks.
pub(crate) fn lap_entries(d: &Value) -> Vec<Entry> {
    let mut out = vec![text("pass", Class::Exact, true, pass_text(d))];
    if let Some(t) = d["track"].as_str() {
        out.push(text("track", Class::Exact, false, t));
    }
    for c in d["checks"].as_array().into_iter().flatten() {
        let name = c["name"].as_str().unwrap_or("?");
        out.push(text(format!("check {name}"), Class::Exact, true, if c["pass"] == true { "pass" } else { "FAIL" }));
    }
    let sessions = d["sessions"].as_array().cloned().unwrap_or_default();
    for (k, s) in sessions.iter().enumerate() {
        // One session; a base from before APE-386 may have had
        // qualifying first.
        let p = match (sessions.len(), s["qualifying"].as_bool()) {
            (1, _) => String::new(),
            (_, Some(true)) => "qualifying ".into(),
            _ => format!("session {} ", k + 1),
        };
        for l in s["laps"].as_array().into_iter().flatten() {
            let n = l["lap"].as_u64().unwrap_or(0);
            if let Some(t) = l["time_s"].as_f64() {
                out.push(num(format!("{p}lap {n} time [s]"), Class::Exact, true, t));
            }
            for (j, sec) in l["sectors_s"].as_array().into_iter().flatten().enumerate() {
                if let Some(t) = sec.as_f64() {
                    out.push(num(format!("{p}lap {n} sector {} [s]", j + 1), Class::Exact, false, t));
                }
            }
            out.push(text(format!("{p}lap {n} validity"), Class::Exact, false, l["validity"].as_str().unwrap_or(if l["valid"] == true { "valid" } else { "invalid" })));
        }
        let mut add = |key: &str, label: &str, class: Class, shown: bool| {
            if let Some(x) = s[key].as_f64() {
                out.push(num(format!("{p}{label}"), class, shown, x));
            }
        };
        add("valid", "valid laps", Class::Exact, true);
        add("best_s", "best lap [s]", Class::Exact, true);
        add("ideal_s", "ideal lap [s]", Class::Exact, false);
        add("simulated_s", "simulated [s]", Class::Exact, false);
        add("furthest_from_centreline_m", "furthest from centreline [m]", Class::Exact, false);
        add("furthest_from_line_m", "furthest from line [m]", Class::Exact, false);
        add("outermost_tire_m", "outermost tire past edge [m]", Class::Exact, false);
        add("real_time_factor", "real-time factor", Class::Info, true);
    }
    out
}

fn pass_text(d: &Value) -> String {
    match (d["pass"].as_bool(), d["failure"].as_str()) {
        (Some(true), _) => "pass".into(),
        (_, Some(f)) => format!("FAIL: {}", f.lines().next().unwrap_or(f)),
        _ => "FAIL".into(),
    }
}

/// The preview's numbers the table always shows.
const PREVIEW_KEYS: [&str; 8] = ["fps", "gpu_frame_mean_ms", "gpu_frame_p99_ms", "set_torque_to_write_p99_ms", "input_to_force_write_p99_ms", "physics_busy_p99_us", "cpu_render_p50_ms", "audio_underruns"];

/// One rendered run's timing (`drive preview`'s `preview`): the gate's
/// numbers (`perf::run_metrics`, the perf preview's and the bench's
/// together), plus input -> photon, the render thread's p99 and the FFB
/// thread's late ticks.
pub(crate) fn render_entries(prefix: &str, r: &Value, bench: bool) -> Vec<Entry> {
    let mut seen: Vec<String> = Vec::new();
    let mut out = Vec::new();
    let gated = if bench { perf::run_metrics(r, true) } else { perf::run_metrics(r, false).into_iter().chain(perf::run_metrics(r, true)).collect() };
    for (k, x) in gated {
        if seen.contains(&k) {
            continue;
        }
        let key = PREVIEW_KEYS.contains(&k.as_str()) && !(bench && k == "fps");
        out.push(num(format!("{prefix}{k}"), Class::Timing, key, x));
        seen.push(k);
    }
    if bench && let Some(fps) = r["fps"].as_f64() {
        // The bench's fps swings 5 to 29 % between runs (perf.rs).
        out.push(num(format!("{prefix}fps"), Class::Info, false, fps));
    }
    let mut add = |k: &str, v: &Value, class: Class| {
        if let Some(x) = v.as_f64() {
            out.push(num(format!("{prefix}{k}"), class, false, x));
        }
    };
    add("input_to_present_p99_ms", &r["latency_ms"]["input_to_present"]["p99"], Class::Timing);
    add("cpu_render_p99_ms", &r["cpu_render_p99_ms"], Class::Timing);
    add("ffb_late_ticks", &r["ffb"]["late_ticks"], Class::Info);
    add("frames", &r["frames"], Class::Info);
    add("draws", &r["draws"], Class::Info);
    add("triangles_m", &r["triangles_m"], Class::Info);
    if let Some(b) = r["budget_pass"].as_bool() {
        out.push(text(format!("{prefix}GPU budget"), Class::Exact, true, if b { "pass" } else { "over" }));
    }
    out
}

/// `drive preview --summary`.
pub(crate) fn preview_entries(d: &Value) -> Vec<Entry> {
    let mut out = vec![text("pass", Class::Info, true, pass_text(d))];
    out.extend(render_entries("preview.", &d["preview"], false));
    out
}

/// `drive bench --summary`: each sky and preset.
pub(crate) fn bench_entries(d: &Value) -> Vec<Entry> {
    let mut out = vec![text("pass", Class::Info, true, pass_text(d))];
    for r in d["runs"].as_array().into_iter().flatten() {
        let q = r["quality"].as_str().unwrap_or("?");
        let prefix = match r["sky"].as_str() {
            Some(sky) => format!("bench.{sky}.{q}."),
            None => format!("bench.{q}."),
        };
        out.extend(render_entries(&prefix, r, true));
    }
    out
}

/// The perf previews of `cargo xtask verify --perf`, named as its gate
/// names them (`perf.*`).
pub(crate) fn perf_entries(d: &Value) -> Vec<Entry> {
    let runs = perf::Runs { previews: vec![d.clone()], bench: None };
    runs.metrics()
        .into_iter()
        .flat_map(|(k, v)| {
            let key = PREVIEW_KEYS.iter().any(|p| k.ends_with(p));
            v.into_iter().map(move |x| num(k.clone(), Class::Timing, key, x))
        })
        .collect()
}

/// `drive scenario`'s summary.jsonl: per scenario and seed, the result,
/// each check, the marks and the key numbers (and car-to-car contacts
/// from a base before APE-386).
pub(crate) fn scenario_entries(jsonl: &str) -> Vec<Entry> {
    let mut out = Vec::new();
    for line in jsonl.lines().filter(|l| !l.trim().is_empty()) {
        let Ok(r) = serde_json::from_str::<Value>(line) else {
            out.push(text(format!("unreadable line {:.40}", line), Class::Exact, true, "?"));
            continue;
        };
        let id = format!("{} seed {}", r["scenario"].as_str().unwrap_or("?"), r["seed"]);
        out.push(text(format!("{id}: result"), Class::Exact, true, r["result"].as_str().unwrap_or("?")));
        let checks = r["checks"].as_array().cloned().unwrap_or_default();
        let ok = checks.iter().filter(|c| c["pass"] == true).count();
        out.push(text(format!("{id}: checks"), Class::Exact, true, format!("{ok}/{}", checks.len())));
        for c in &checks {
            let verdict = if c["pass"] == true { "pass" } else { "FAIL" };
            out.push(text(format!("{id}: check {}", c["name"].as_str().unwrap_or("?")), Class::Exact, false, format!("{verdict}: {}", c["detail"].as_str().unwrap_or(""))));
        }
        if let Some(e) = r["error"].as_str() {
            out.push(text(format!("{id}: error"), Class::Exact, true, e));
        }
        if let Some(x) = r["contacts"].as_f64() {
            out.push(num(format!("{id}: contacts"), Class::Exact, true, x));
        }
        if let Some(x) = r["max_impulse"].as_f64() {
            out.push(num(format!("{id}: max impulse [N s]"), Class::Exact, true, x));
        }
        if let Some(x) = r["sim_s"].as_f64() {
            out.push(num(format!("{id}: simulated [s]"), Class::Exact, false, x));
        }
        if let Some(marks) = r["marks"].as_object() {
            for (m, t) in marks {
                if let Some(t) = t.as_f64() {
                    out.push(num(format!("{id}: {m} at [s]"), Class::Exact, false, t));
                }
            }
        }
        // A spec's assertions' numbers (APE-333).
        if let Some(metrics) = r["metrics"].as_object() {
            for (m, v) in metrics {
                if let Some(v) = v.as_f64() {
                    out.push(num(format!("{id}: {m}"), Class::Exact, false, v));
                }
            }
        }
        if let Some(n) = r["numbers"].as_str().filter(|n| !n.is_empty()) {
            out.push(text(format!("{id}: numbers"), Class::Exact, true, n));
        }
        if let Some(x) = r["wall_s"].as_f64() {
            out.push(num(format!("{id}: wall [s]"), Class::Info, false, x));
        }
    }
    out
}

// --- Numbers from printed output --------------------------------------------

/// Lines that time the run or name its files rather than measure the
/// physics: never compared.
const TIMING_WORDS: [&str; 12] = [" us per", "cost per", "elapsed", "took", "gpu lock", "summary:", "traces:", "replay:", "waited", "compiling", "finished", "running `"];

/// Whether the number at `span` of `line` is wall-clock time: `simulated
/// in 5.26 s`, `planned in 405 ms`, `33x real time`, `wall 3.1 s`. Shown,
/// never flagged; the line's other numbers still count. (A bare `in 50
/// ms` is simulated time in the rigs: compared.)
fn wall_clock(line: &str, (a, b): (usize, usize)) -> bool {
    let before = line[..a].to_lowercase();
    let after = line[b..].to_lowercase();
    let unit = [" s", " ms", " us"].iter().any(|u| after.starts_with(u) && !after[u.len()..].starts_with(|c: char| c.is_alphanumeric()));
    let timed = ["simulated in ", "planned in ", "computed in ", "built in ", "wall ", "wall: "].iter().any(|w| before.ends_with(w));
    (unit && timed) || after.starts_with("x real") || after.starts_with(" s wall") || after.starts_with(" ms wall")
}

/// A line's numbers and its template (each number replaced by `#`).
/// A number starts at a digit (or a sign or point before one) that does
/// not continue a word: `p99`, `c0`, `APE-218` and `ff1600` have none,
/// `0-100 km/h` has 0 and 100, `-8.57` is negative.
pub(crate) fn split_numbers(line: &str) -> (String, Vec<f64>, Vec<(usize, usize)>) {
    let b = line.as_bytes();
    let word = |c: u8| c.is_ascii_alphanumeric() || c == b'_';
    let (mut template, mut nums, mut spans) = (String::new(), Vec::new(), Vec::new());
    let mut i = 0;
    while i < b.len() {
        let prev = if i > 0 { b[i - 1] } else { b' ' };
        let digit_at = |k: usize| k < b.len() && b[k].is_ascii_digit();
        let mut j = i;
        if (b[j] == b'-' || b[j] == b'+') && !word(prev) && prev != b')' && prev != b'.' && (digit_at(j + 1) || (j + 2 < b.len() && b[j + 1] == b'.' && digit_at(j + 2))) {
            j += 1;
        }
        // After a hyphen: `0-100` is two numbers, `APE-218` a name.
        // After a point: `v1.2` continues a name, `20..114` is a range.
        let decimal = prev == b'.' && i >= 2 && b[i - 2].is_ascii_alphanumeric();
        let hyphenated = prev == b'-' && i >= 2 && b[i - 2].is_ascii_alphabetic();
        let starts = if j == i { digit_at(i) && !word(prev) && !decimal && !hyphenated } else { true };
        if starts {
            let mut k = j;
            while digit_at(k) {
                k += 1;
            }
            if k < b.len() && b[k] == b'.' && digit_at(k + 1) {
                k += 1;
                while digit_at(k) {
                    k += 1;
                }
            }
            if k < b.len() && (b[k] == b'e' || b[k] == b'E') {
                let e = if k + 1 < b.len() && (b[k + 1] == b'-' || b[k + 1] == b'+') { k + 2 } else { k + 1 };
                if digit_at(e) {
                    k = e;
                    while digit_at(k) {
                        k += 1;
                    }
                }
            }
            if let Ok(x) = line[i..k].parse::<f64>() {
                template.push('#');
                nums.push(x);
                spans.push((i, k));
                i = k;
                continue;
            }
        }
        let c = line[i..].chars().next().unwrap_or(' ');
        template.push(c);
        i += c.len_utf8();
    }
    (template, nums, spans)
}

/// Whether a line has a word (four letters or more in a row): a heading
/// or a labelled line, not a table row of numbers and units.
fn has_word(template: &str) -> bool {
    let mut run = 0;
    template.chars().any(|c| {
        run = if c.is_alphabetic() { run + 1 } else { 0 };
        run >= 4
    })
}

/// A printed line, ready to match: where it was, its template, numbers.
#[derive(Debug, Clone)]
struct Line {
    text: String,
    /// The last heading above it (a line with words), for a table row's
    /// label.
    heading: String,
    template: String,
    nums: Vec<f64>,
    spans: Vec<(usize, usize)>,
}

fn lines(log: &str) -> Vec<(String, Line)> {
    let mut seen: HashMap<String, usize> = HashMap::new();
    let mut heading = String::new();
    let mut out = Vec::new();
    for raw in log.lines() {
        let text = raw.trim_end().to_string();
        let lower = text.to_lowercase();
        if text.trim().is_empty() || TIMING_WORDS.iter().any(|w| lower.contains(w)) {
            continue;
        }
        let (template, nums, spans) = split_numbers(&text);
        let wordy = has_word(&template);
        let occurrence = seen.entry(template.clone()).or_insert(0);
        let key = format!("{template}\u{1}{occurrence}");
        *occurrence += 1;
        out.push((key, Line { text: text.clone(), heading: heading.clone(), template, nums, spans }));
        if wordy {
            heading = text.trim().to_string();
        }
    }
    out
}

/// The label for number `k` of a line: the line with that number in
/// brackets, spaces collapsed, cut to about 90 characters around it; a
/// row of bare numbers gets its heading in front.
fn number_label(l: &Line, k: usize) -> String {
    let (a, b) = l.spans[k];
    let marked = format!("{}[{}]{}", &l.text[..a], &l.text[a..b], &l.text[b..]);
    let collapsed = marked.split_whitespace().collect::<Vec<_>>().join(" ");
    let at = collapsed.find('[').unwrap_or(0);
    let cut = |s: &str, from: usize, to: usize| -> String {
        let chars: Vec<char> = s.chars().collect();
        let (from, to) = (from.min(chars.len()), to.min(chars.len()));
        format!("{}{}{}", if from > 0 { "..." } else { "" }, chars[from..to].iter().collect::<String>(), if to < chars.len() { "..." } else { "" })
    };
    let at_char = collapsed[..at].chars().count();
    let body = cut(&collapsed, at_char.saturating_sub(55), at_char + 35);
    let wordy = has_word(&l.template);
    if !wordy && !l.heading.is_empty() {
        let h = l.heading.split_whitespace().collect::<Vec<_>>().join(" ");
        format!("{} > {body}", cut(&h, 0, 50))
    } else {
        body
    }
}

/// Every number a run printed, matched to the other side's by its line's
/// template and that template's occurrence: entries for a [`Sheet`]
/// (`class`: Exact for deterministic tools, Info for timed runs), and
/// the lines only this side printed.
pub(crate) fn text_entries(log: &str, class: Class) -> (Vec<Entry>, Vec<(String, String)>) {
    let mut out = Vec::new();
    let mut keys = Vec::new();
    for (key, l) in lines(log) {
        for (k, x) in l.nums.iter().enumerate() {
            let class = if wall_clock(&l.text, l.spans[k]) { Class::Info } else { class };
            out.push(Entry { name: format!("{key}\u{1}{k}"), label: Some(number_label(&l, k)), class, key: false, value: V::Num(*x) });
        }
        keys.push((key, l.text));
    }
    (out, keys)
}

/// The lines one side printed that the other did not (by template and
/// occurrence): (only in base, only in now).
pub(crate) fn unmatched(base: &[(String, String)], now: &[(String, String)]) -> (Vec<String>, Vec<String>) {
    let has = |set: &[(String, String)], k: &str| set.iter().any(|(x, _)| x == k);
    let only = |a: &[(String, String)], b: &[(String, String)]| a.iter().filter(|(k, _)| !has(b, k)).map(|(_, t)| t.trim().to_string()).collect::<Vec<_>>();
    (only(base, now), only(now, base))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sheet(class: Class, name: &str, base: &[f64], now: &[f64]) -> Row {
        let mut s = Sheet::default();
        for &x in base {
            s.push(Side::Base, vec![num(name, class, true, x)]);
        }
        for &x in now {
            s.push(Side::Now, vec![num(name, class, true, x)]);
        }
        s.rows().remove(0)
    }

    #[test]
    fn exact_metrics_flag_any_change() {
        assert_eq!(sheet(Class::Exact, "lap 1 time [s]", &[81.234], &[81.234]).flag, Flag::Same);
        let r = sheet(Class::Exact, "lap 1 time [s]", &[81.234], &[81.2341]);
        assert_eq!(r.flag, Flag::Changed);
        assert!(r.flag.flagged());
        // Printed alike, so both with more digits.
        let c = r.cells();
        assert_eq!((c[1].as_str(), c[2].as_str()), ("81.234000", "81.234100"));
        assert_eq!(sheet(Class::Info, "real-time factor", &[20.0], &[25.0]).flag, Flag::Info);
    }

    #[test]
    fn timing_metrics_use_the_gates_tolerances() {
        // GPU frame mean: +10 %, floor 0.03 ms.
        let r = sheet(Class::Timing, "preview.gpu_frame_mean_ms", &[2.0], &[2.15]);
        assert_eq!(r.flag, Flag::Noise);
        assert_eq!(r.tolerance, Some(0.2));
        assert_eq!(sheet(Class::Timing, "preview.gpu_frame_mean_ms", &[2.0], &[2.3]).flag, Flag::Worse);
        assert_eq!(sheet(Class::Timing, "preview.gpu_frame_mean_ms", &[2.0], &[1.7]).flag, Flag::Better);
        // fps gets worse downwards.
        assert_eq!(sheet(Class::Timing, "perf.fps", &[240.0], &[200.0]).flag, Flag::Worse);
        assert_eq!(sheet(Class::Timing, "perf.fps", &[200.0], &[240.0]).flag, Flag::Better);
        // Medians of the repeats, with their spread.
        let r = sheet(Class::Timing, "perf.fps", &[230.0, 240.0, 100.0], &[239.0, 238.0, 240.0]);
        assert_eq!(r.base, Some(V::Num(230.0)));
        assert_eq!(r.base_spread, Some((100.0, 240.0)));
        assert_eq!(r.flag, Flag::Noise);
    }

    #[test]
    fn missing_metrics_and_texts() {
        let mut s = Sheet::default();
        s.push(Side::Base, vec![num("a", Class::Exact, false, 1.0), text("check x", Class::Exact, true, "pass")]);
        s.push(Side::Now, vec![num("b", Class::Exact, false, 1.0), text("check x", Class::Exact, true, "FAIL")]);
        let rows = s.rows();
        let flag = |n: &str| rows.iter().find(|r| r.name == n).unwrap().flag;
        assert_eq!((flag("a"), flag("b"), flag("check x")), (Flag::Gone, Flag::New, Flag::Changed));
        let (md, left_out) = table(&rows, 10);
        assert_eq!(left_out, 0);
        assert!(md.contains("| check x | pass | FAIL | changed | **changed** |"), "{md}");
    }

    #[test]
    fn the_table_keeps_the_flagged_rows_when_cut() {
        let mut s = Sheet::default();
        for k in 0..10 {
            s.push(Side::Base, vec![num(format!("m{k}"), Class::Exact, true, 1.0)]);
            s.push(Side::Now, vec![num(format!("m{k}"), Class::Exact, true, if k == 7 { 2.0 } else { 1.0 })]);
        }
        let (md, left_out) = table(&s.rows(), 3);
        assert_eq!(left_out, 7);
        assert!(md.contains("| m7 | 1 | 2 | +1 (+100.0 %) | **changed** |"), "{md}");
    }

    #[test]
    fn numbers_in_printed_lines() {
        let (t, n, _) = split_numbers("  Fz   1500 N: peak    2100 N  mu 1.400  at deg -7.00 (p99 c0 APE-218, 0-100 km/h, 1e-3)");
        assert_eq!(n, vec![1500.0, 2100.0, 1.4, -7.0, 0.0, 100.0, 1e-3]);
        assert_eq!(t, "  Fz   # N: peak    # N  mu #  at deg # (p99 c0 APE-218, #-# km/h, #)");
        let (_, n, _) = split_numbers("ff1600 x2 v1.2 +0.020 deg/kN, 25.0%");
        assert_eq!(n, vec![0.02, 25.0]);
        let (t, n, _) = split_numbers("  4  262..347   C   203 C");
        assert_eq!(n, vec![4.0, 262.0, 347.0, 203.0]);
        assert_eq!(t, "  #  #..#   C   # C");
    }

    #[test]
    fn printed_output_compares_line_by_line() {
        let base = "tire: x\npure lateral:\n  Fz 750 N: peak 1080 N\n      0   0.00   8.38\n     25  -8.57   8.27\ncost per wheel step: 0.391 us\n175 s simulated in 5.26 s (33x real time); settles in 0.29 s\nold line\n";
        let now = "tire: x\npure lateral:\n  Fz 750 N: peak 1081 N\n      0   0.00   8.38\n     25  -8.57   8.30\ncost per wheel step: 0.5 us\n175 s simulated in 4.90 s (36x real time); settles in 0.29 s\nnew line\n";
        let (b, bk) = text_entries(base, Class::Exact);
        let (n, nk) = text_entries(now, Class::Exact);
        let mut s = Sheet::default();
        s.push(Side::Base, b);
        s.push(Side::Now, n);
        let changed: Vec<Row> = s.rows().into_iter().filter(|r| r.flag.flagged()).collect();
        assert_eq!(changed.len(), 2, "{changed:?}");
        assert_eq!(changed[0].label, "Fz 750 N: peak [1080] N");
        assert_eq!(changed[1].label, "Fz 750 N: peak 1080 N > 25 -8.57 [8.27]");
        assert_eq!(unmatched(&bk, &nk), (vec!["old line".to_string()], vec!["new line".to_string()]));
    }

    #[test]
    fn scenario_lines_become_metrics() {
        let jsonl = r#"{"scenario":"spin_recovery","seed":1,"result":"pass","sim_s":20.5,"wall_s":3.1,"max_impulse":0.0,"set":{},"marks":{"racing again":12.25},"numbers":"racing at 12.3 s","checks":[{"name":"c0 spins","pass":true,"detail":"at 1.2 s"}],"error":null,"trace":"x"}"#;
        let e = scenario_entries(jsonl);
        let names: Vec<&str> = e.iter().map(|e| e.name.as_str()).collect();
        assert!(names.contains(&"spin_recovery seed 1: result"));
        assert!(names.contains(&"spin_recovery seed 1: check c0 spins"));
        assert!(names.contains(&"spin_recovery seed 1: racing again at [s]"));
    }

    #[test]
    fn lap_summaries_become_metrics() {
        let d = json!({ "pass": true, "track": "zandvoort", "checks": [{ "name": "laps_valid", "pass": true }],
            "sessions": [{ "laps": [{ "lap": 1, "time_s": 81.5, "sectors_s": [20.0, 30.0, 31.5], "valid": true, "validity": "valid" }], "valid": 1, "best_s": 81.5, "real_time_factor": 27.0 }] });
        let e = lap_entries(&d);
        let get = |n: &str| e.iter().find(|e| e.name == n).map(|e| (e.class, e.value.clone()));
        assert_eq!(get("lap 1 time [s]"), Some((Class::Exact, V::Num(81.5))));
        assert_eq!(get("lap 1 sector 2 [s]"), Some((Class::Exact, V::Num(30.0))));
        assert_eq!(get("real-time factor"), Some((Class::Info, V::Num(27.0))));
        assert_eq!(get("check laps_valid"), Some((Class::Exact, V::Text("pass".into()))));
    }
}
