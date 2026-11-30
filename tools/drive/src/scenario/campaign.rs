use super::runner::{self, Job};
use crate::trace::{Event, What};
use super::{Params, Run, Scenario};
use serde::{Deserialize, Serialize};
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

pub const DIR: &str = "campaigns";

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Campaign {
    pub name: String,
    pub about: String,
    pub scenario: String,
    #[serde(default = "two")]
    pub seeds: u64,
    #[serde(default = "default_incidents")]
    pub incidents: Vec<String>,
    #[serde(rename = "sweep")]
    pub sweeps: Vec<Sweep>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sweep {
    pub name: String,
    pub keys: Vec<String>,
    pub values: Vec<f64>,
}

fn two() -> u64 {
    2
}

pub const INCIDENTS: [&str; 5] = ["spin", "off", "barrier", "marshal.reset", "lap.invalid"];

fn default_incidents() -> Vec<String> {
    INCIDENTS.iter().map(|s| s.to_string()).collect()
}

impl Campaign {
    pub fn parse(text: &str, shown: &str, stem: &str) -> Result<Self, String> {
        let c: Campaign = toml::from_str(text).map_err(|e| format!("{shown}: {e}"))?;
        if c.name != stem {
            return Err(format!("{shown}: name {:?} is not the file's name {stem:?}", c.name));
        }
        if c.seeds == 0 {
            return Err(format!("{shown}: seeds 0: expected 1 or more"));
        }
        if c.sweeps.is_empty() {
            return Err(format!("{shown}: no [[sweep]]: a campaign sweeps at least one key"));
        }
        for s in &c.sweeps {
            if s.keys.is_empty() || s.values.is_empty() {
                return Err(format!("{shown}: sweep {:?} needs keys and values", s.name));
            }
            if let Some(v) = s.values.iter().find(|v| !v.is_finite()) {
                return Err(format!("{shown}: sweep {:?}: {v} is not a finite number", s.name));
            }
        }
        if let Some(i) = c.incidents.iter().find(|i| !INCIDENTS.contains(&i.as_str())) {
            return Err(format!("{shown}: incident {i:?}: expected one of {INCIDENTS:?}"));
        }
        Ok(c)
    }

    pub fn load(path: &Path) -> Result<Self, String> {
        let shown = apex_evidence::slash(path);
        let text = fs::read_to_string(path).map_err(|e| format!("{shown}: {e}"))?;
        let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or_default();
        Self::parse(&text, &shown, stem)
    }

    pub fn cells(&self) -> Vec<Cell> {
        let mut cells = vec![Cell::default()];
        for (axis, sweep) in self.sweeps.iter().enumerate() {
            cells = cells
                .into_iter()
                .flat_map(|c| {
                    sweep.values.iter().enumerate().map(move |(i, &v)| {
                        let mut c = c.clone();
                        c.at.push(i);
                        c.values.push(v);
                        c.set.extend(sweep.keys.iter().map(|k| (k.clone(), v)));
                        debug_assert_eq!(c.at.len(), axis + 1);
                        c
                    })
                })
                .collect();
        }
        cells
    }

    pub fn label(&self, cell: &Cell) -> String {
        self.sweeps.iter().zip(&cell.values).map(|(s, v)| format!("{}={v}", s.name)).collect::<Vec<_>>().join(" ")
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Cell {
    pub at: Vec<usize>,
    pub values: Vec<f64>,
    pub set: Vec<(String, f64)>,
}

pub fn all(data: &Path) -> Result<Vec<(PathBuf, Campaign)>, String> {
    let dir = data.join(DIR);
    let mut files: Vec<PathBuf> = fs::read_dir(&dir).map_err(|e| format!("{}: {e}", dir.display()))?.filter_map(|e| e.ok().map(|e| e.path())).filter(|p| p.extension().is_some_and(|x| x == "toml")).collect();
    files.sort();
    files.into_iter().map(|p| Campaign::load(&p).map(|c| (p, c))).collect()
}

pub fn find(data: &Path, name: &str) -> Result<(PathBuf, Campaign), String> {
    all(data)?.into_iter().find(|(_, c)| c.name == name).ok_or_else(|| format!("no campaign {name:?} (`drive campaign list` lists them)"))
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Behaviour {
    pub campaign: String,
    pub scenario: String,
    pub cell: String,
    pub seed: u64,
    pub set: Vec<(String, f64)>,
    pub result: String,
    pub clean: bool,
    pub incidents: u32,
    pub first_incident: Option<(f64, String)>,
    pub sim_s: f64,
    pub laps: u32,
    pub valid_laps: u32,
    pub best_lap_s: Option<f64>,
    pub spins: u32,
    pub offs: u32,
    pub off_s: f64,
    pub barrier_hits: u32,
    pub marshal_resets: u32,
    pub invalidations: u32,
    pub peak_slip_deg: Option<f64>,
    pub peak_yaw_rate_deg_s: Option<f64>,
    pub peak_lat_g: Option<f64>,
    pub peak_offset_m: Option<f64>,
    pub distance_m: Option<f64>,
    pub metrics: Vec<(String, f64)>,
    pub failed: Vec<String>,
    pub trace: String,
    pub repro: String,
}

impl Behaviour {
    pub fn of(campaign: &Campaign, cell: &Cell, r: &Run, trace: &Path) -> Self {
        let mine = |name: &'static str| r.events.iter().filter(move |e| e.car == 0 && e.name() == name);
        let count = |name: &'static str| mine(name).count() as u32;
        let incident = |e: &&Event| campaign.incidents.iter().any(|i| i == e.name());
        let first_incident = r.events.iter().filter(|e| e.car == 0).find(incident).map(|e| (e.t, e.name().to_string()));
        let incidents = r.events.iter().filter(|e| e.car == 0).filter(incident).count() as u32;
        let laps: Vec<(f64, bool)> = mine("lap").filter_map(|e| match e.what { What::Lap { time, valid, .. } => Some((time, valid)), _ => None }).collect();
        let off_s = mine("off.end").filter_map(|e| match e.what { What::OffEnd { dur } => Some(dur), _ => None }).sum();
        let peak = |name: &str, f: fn(f64) -> f64| {
            let c = super::spec::channel(name)?;
            r.telemetry.as_ref().and_then(|t| t.col(c).map(f).reduce(f64::max))
        };
        let result = if r.error.is_some() { "error" } else if r.passed() { "pass" } else { "fail" };
        let failed: Vec<String> = r.error.iter().cloned().chain(r.verdicts.iter().filter(|v| !v.1).map(|(n, _, w)| format!("{n}: {w}"))).collect();
        Behaviour {
            campaign: campaign.name.clone(),
            scenario: r.scenario.name.to_string(),
            cell: campaign.label(cell),
            seed: r.seed,
            set: cell.set.clone(),
            result: result.into(),
            clean: r.passed() && incidents == 0,
            incidents,
            first_incident,
            sim_s: r.t,
            laps: laps.len() as u32,
            valid_laps: laps.iter().filter(|l| l.1).count() as u32,
            best_lap_s: laps.iter().map(|l| l.0).reduce(f64::min),
            spins: count("spin"),
            offs: count("off"),
            off_s,
            barrier_hits: count("barrier"),
            marshal_resets: count("marshal.reset"),
            invalidations: count("lap.invalid"),
            peak_slip_deg: peak("abs_slip", f64::abs),
            peak_yaw_rate_deg_s: peak("yaw_rate", f64::abs),
            peak_lat_g: peak("lat_g", f64::abs),
            peak_offset_m: peak("abs_offset", f64::abs),
            distance_m: r.telemetry.as_ref().and_then(|t| super::spec::channel("distance").and_then(|c| t.col(c).last())),
            metrics: r.metrics.iter().filter_map(|m| m.value.map(|v| (format!("{} [{}]", m.name, m.unit), v))).collect(),
            failed,
            trace: apex_evidence::slash(trace),
            repro: repro(r.scenario.name, r.seed, &cell.set, r.params.car.as_deref()),
        }
    }
}

pub fn repro(scenario: &str, seed: u64, set: &[(String, f64)], car: Option<&str>) -> String {
    let mut args = vec![scenario.to_string(), "--seed".into(), seed.to_string()];
    args.extend(runner::set_args(set));
    args.extend(runner::car_args(car));
    runner::command(&args)
}

#[derive(Debug, Clone)]
pub struct Options {
    pub seeds: Option<u64>,
    pub jobs: usize,
    pub out: PathBuf,
    pub data: PathBuf,
    pub car: Option<String>,
}

pub fn default_out() -> PathBuf {
    PathBuf::from("out/campaign")
}

pub struct Outcome {
    pub runs: Vec<Behaviour>,
    pub report: String,
    pub dir: PathBuf,
}

pub fn run_campaign(campaign: &Campaign, o: &Options) -> Result<Outcome, String> {
    let scenario: &'static Scenario = super::find_in(&o.data, &campaign.scenario)?;
    let keys: Vec<(String, f64)> = campaign.sweeps.iter().flat_map(|s| s.keys.iter().map(|k| (k.clone(), 0.0))).collect();
    runner::check_set(&[scenario], &keys).map_err(|e| format!("campaign {}: {e}", campaign.name))?;
    let seeds = o.seeds.unwrap_or(campaign.seeds);
    let cells = campaign.cells();
    let jobs: Vec<(usize, Job)> = cells.iter().enumerate().flat_map(|(i, c)| (1..=seeds).map(move |seed| (i, Job { scenario, seed, params: Params::of(scenario, &c.set).with_car(o.car.as_deref()) }))).collect();
    let car = o.car.as_deref().map_or(String::new(), |c| format!(" with {c}"));
    println!("campaign {}: {} cells x {seeds} seeds of {}{car} on {} threads", campaign.name, cells.len(), scenario.name, o.jobs.min(jobs.len()).max(1));
    let wall = Instant::now();
    let which: Vec<usize> = jobs.iter().map(|j| j.0).collect();
    let runs = runner::run_jobs(jobs.into_iter().map(|j| j.1).collect(), o.jobs, &o.data)?;
    let wall = wall.elapsed().as_secs_f64();
    let dir = o.out.join(&campaign.name);
    if dir.exists() {
        fs::remove_dir_all(dir.join("runs")).ok();
    }
    let mut out = Vec::with_capacity(runs.len());
    for (r, &i) in runs.iter().zip(&which) {
        let trace = dir.join("runs").join(cell_dir(&cells[i])).join(format!("{}.trace", r.seed));
        write_run(r, &trace)?;
        out.push(Behaviour::of(campaign, &cells[i], r, &trace));
    }
    let simulated: f64 = runs.iter().map(|r| r.t).sum();
    let report = report(campaign, &cells, &out) + &format!("\n{} runs; {simulated:.0} s simulated in {wall:.1} s\n", out.len());
    fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let lines: Vec<String> = out.iter().map(|b| serde_json::to_string(b).map_err(|e| e.to_string())).collect::<Result<_, _>>()?;
    fs::write(dir.join("runs.jsonl"), lines.join("\n") + "\n").map_err(|e| e.to_string())?;
    fs::write(dir.join("runs.csv"), csv(&out)).map_err(|e| e.to_string())?;
    fs::write(dir.join("report.md"), &report).map_err(|e| e.to_string())?;
    Ok(Outcome { runs: out, report, dir })
}

fn cell_dir(cell: &Cell) -> String {
    cell.at.iter().map(usize::to_string).collect::<Vec<_>>().join("-")
}

fn write_run(r: &Run, trace: &Path) -> Result<(), String> {
    if let Some(d) = trace.parent() {
        fs::create_dir_all(d).map_err(|e| format!("{}: {e}", d.display()))?;
    }
    fs::write(trace, runner::trace_text(r)).map_err(|e| format!("{}: {e}", trace.display()))?;
    if let Some(m) = &r.min_trace {
        fs::write(trace.with_extension("min.trace"), m).map_err(|e| e.to_string())?;
    }
    Ok(())
}

const CSV_COLUMNS: [&str; 22] = [
    "cell", "seed", "result", "clean", "incidents", "first_incident_s", "first_incident", "sim_s", "laps", "valid_laps", "best_lap_s", "spins", "offs", "off_s", "barrier_hits", "marshal_resets", "invalidations", "peak_slip_deg", "peak_yaw_rate_deg_s", "peak_lat_g", "peak_offset_m", "distance_m",
];

fn csv(runs: &[Behaviour]) -> String {
    let opt = |v: Option<f64>| v.map_or(String::new(), |v| format!("{v:.3}"));
    let mut s = CSV_COLUMNS.join(",") + "\n";
    for b in runs {
        let row = [
            format!("\"{}\"", b.cell),
            b.seed.to_string(),
            b.result.clone(),
            b.clean.to_string(),
            b.incidents.to_string(),
            opt(b.first_incident.as_ref().map(|f| f.0)),
            b.first_incident.as_ref().map_or(String::new(), |f| f.1.clone()),
            format!("{:.3}", b.sim_s),
            b.laps.to_string(),
            b.valid_laps.to_string(),
            opt(b.best_lap_s),
            b.spins.to_string(),
            b.offs.to_string(),
            format!("{:.3}", b.off_s),
            b.barrier_hits.to_string(),
            b.marshal_resets.to_string(),
            b.invalidations.to_string(),
            opt(b.peak_slip_deg),
            opt(b.peak_yaw_rate_deg_s),
            opt(b.peak_lat_g),
            opt(b.peak_offset_m),
            opt(b.distance_m),
        ];
        s += &row.join(",");
        s.push('\n');
    }
    s
}

fn median(mut v: Vec<f64>) -> Option<f64> {
    if v.is_empty() {
        return None;
    }
    v.sort_by(f64::total_cmp);
    let n = v.len();
    Some(if n % 2 == 1 { v[n / 2] } else { 0.5 * (v[n / 2 - 1] + v[n / 2]) })
}

#[derive(Debug, Clone, PartialEq)]
pub struct CellSummary {
    pub label: String,
    pub runs: usize,
    pub passed: usize,
    pub clean: usize,
    pub incidents: u32,
    pub median_lap: Option<f64>,
    pub median_slip: Option<f64>,
    pub marshal: u32,
}

impl CellSummary {
    pub fn of(label: &str, runs: &[&Behaviour]) -> Self {
        CellSummary {
            label: label.to_string(),
            runs: runs.len(),
            passed: runs.iter().filter(|b| b.result == "pass").count(),
            clean: runs.iter().filter(|b| b.clean).count(),
            incidents: runs.iter().map(|b| b.incidents).sum(),
            median_lap: median(runs.iter().filter_map(|b| b.best_lap_s).collect()),
            median_slip: median(runs.iter().filter_map(|b| b.peak_slip_deg).collect()),
            marshal: runs.iter().map(|b| b.marshal_resets).sum(),
        }
    }

    pub fn all_clean(&self) -> bool {
        self.runs > 0 && self.clean == self.runs
    }
}

fn summaries(campaign: &Campaign, cells: &[Cell], runs: &[Behaviour]) -> Vec<CellSummary> {
    cells
        .iter()
        .map(|c| {
            let label = campaign.label(c);
            let mine: Vec<&Behaviour> = runs.iter().filter(|b| b.cell == label).collect();
            CellSummary::of(&label, &mine)
        })
        .collect()
}

pub fn limits(campaign: &Campaign, cells: &[Cell], sums: &[CellSummary], runs: &[Behaviour]) -> Vec<String> {
    let first = &campaign.sweeps[0];
    let mut rows: Vec<Vec<usize>> = Vec::new();
    for (i, c) in cells.iter().enumerate() {
        match rows.iter_mut().find(|r| cells[r[0]].at[1..] == c.at[1..]) {
            Some(r) => r.push(i),
            None => rows.push(vec![i]),
        }
    }
    rows.iter()
        .map(|row| {
            let mut row = row.clone();
            row.sort_by_key(|&i| cells[i].at[0]);
            let rest = campaign.sweeps[1..].iter().zip(&cells[row[0]].values[1..]).map(|(s, v)| format!("{}={v}", s.name)).collect::<Vec<_>>().join(" ");
            let at = if rest.is_empty() { String::new() } else { format!(" at {rest}") };
            let broken = row.iter().position(|&i| !sums[i].all_clean());
            match broken {
                None => format!("{}{at}: clean through {} (the whole sweep)", first.name, cells[*row.last().unwrap_or(&0)].values[0]),
                Some(0) => format!("{}{at}: not clean at {} already: {}", first.name, cells[row[0]].values[0], first_failure(&sums[row[0]].label, runs)),
                Some(k) => format!("{}{at}: clean through {}, first incident at {}: {}", first.name, cells[row[k - 1]].values[0], cells[row[k]].values[0], first_failure(&sums[row[k]].label, runs)),
            }
        })
        .collect()
}

fn first_failure(label: &str, runs: &[Behaviour]) -> String {
    match runs.iter().find(|b| b.cell == label && !b.clean) {
        Some(b) => {
            let what = b.first_incident.as_ref().map_or_else(|| b.failed.first().cloned().unwrap_or_default(), |(t, n)| format!("{n} at {t:.1} s"));
            format!("seed {} {what}", b.seed)
        }
        None => String::new(),
    }
}

fn report(campaign: &Campaign, cells: &[Cell], runs: &[Behaviour]) -> String {
    let sums = summaries(campaign, cells, runs);
    let mut s = format!("# Campaign {}\n\n{}\n\nScenario `{}`, {} cells.\n\n", campaign.name, campaign.about, campaign.scenario, cells.len());
    s += "| cell | runs | pass | clean | incidents | marshal | median best lap s | median peak slip deg |\n|---|---|---|---|---|---|---|---|\n";
    let opt = |v: Option<f64>| v.map_or("-".to_string(), |v| format!("{v:.3}"));
    for c in &sums {
        let _ = writeln!(s, "| {} | {} | {} | {} | {} | {} | {} | {} |", c.label, c.runs, c.passed, c.clean, c.incidents, c.marshal, opt(c.median_lap), opt(c.median_slip));
    }
    s += "\n## Limits\n\n";
    for l in limits(campaign, cells, &sums, runs) {
        let _ = writeln!(s, "- {l}");
    }
    let unclean: Vec<&Behaviour> = runs.iter().filter(|b| !b.clean).collect();
    if !unclean.is_empty() {
        s += "\n## Reproductions\n\n";
        for b in unclean {
            let what = match (&b.first_incident, b.failed.first()) {
                (_, Some(f)) => format!("FAIL {f}"),
                (Some((t, n)), None) => format!("{} incidents, first {n} at {t:.1} s", b.incidents),
                (None, None) => String::new(),
            };
            let _ = writeln!(s, "- {} seed {}: {what}; trace `{}`\n  `{}`", b.cell, b.seed, b.trace, b.repro);
        }
    }
    s
}

pub fn read_runs(path: &Path) -> Result<Vec<Behaviour>, String> {
    let file = if path.is_dir() { path.join("runs.jsonl") } else { path.to_path_buf() };
    let text = fs::read_to_string(&file).map_err(|e| format!("{}: {e}", file.display()))?;
    text.lines().filter(|l| !l.trim().is_empty()).map(|l| serde_json::from_str(l).map_err(|e| format!("{}: {e}", file.display()))).collect()
}

pub fn compare(base: &[Behaviour], now: &[Behaviour]) -> (String, usize) {
    let mut labels: Vec<&str> = Vec::new();
    for b in base.iter().chain(now) {
        if !labels.contains(&b.cell.as_str()) {
            labels.push(&b.cell);
        }
    }
    let opt = |v: Option<f64>| v.map_or("-".to_string(), |v| format!("{v:.3}"));
    let mut s = String::from("| cell | clean | incidents | marshal | median best lap s | median peak slip deg |\n|---|---|---|---|---|---|\n");
    let mut changed = 0;
    for label in labels {
        let pick = |v: &[Behaviour]| {
            let mine: Vec<&Behaviour> = v.iter().filter(|b| b.cell == label).collect();
            CellSummary::of(label, &mine)
        };
        let (a, b) = (pick(base), pick(now));
        let moved = |x: Option<f64>, y: Option<f64>| x.map(f64::to_bits) != y.map(f64::to_bits);
        let differs = a.clean != b.clean || a.runs != b.runs || a.incidents != b.incidents || a.marshal != b.marshal || moved(a.median_lap, b.median_lap) || moved(a.median_slip, b.median_slip);
        if !differs {
            continue;
        }
        changed += 1;
        let pair = |x: String, y: String| if x == y { x } else { format!("{x} -> {y}") };
        let _ = writeln!(
            s,
            "| {label} | {} | {} | {} | {} | {} |",
            pair(format!("{}/{}", a.clean, a.runs), format!("{}/{}", b.clean, b.runs)),
            pair(a.incidents.to_string(), b.incidents.to_string()),
            pair(a.marshal.to_string(), b.marshal.to_string()),
            pair(opt(a.median_lap), opt(b.median_lap)),
            pair(opt(a.median_slip), opt(b.median_slip)),
        );
    }
    if changed == 0 {
        s = "every cell identical\n".into();
    }
    (s, changed)
}

pub fn list_text(data: &Path) -> String {
    let mut s = String::new();
    match all(data) {
        Ok(v) => {
            for (_, c) in v {
                let cells: usize = c.sweeps.iter().map(|s| s.values.len()).product();
                let _ = writeln!(s, "{} ({}, {cells} cells x {} seeds): {}", c.name, c.scenario, c.seeds, c.about);
                for sw in &c.sweeps {
                    let _ = writeln!(s, "    sweep {} ({}): {:?}", sw.name, sw.keys.join(", "), sw.values);
                }
            }
        }
        Err(e) => {
            let _ = writeln!(s, "not read: {e}");
        }
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    fn data() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    const TWO_BY_TWO: &str = r#"
name = "t"
about = "a test"
scenario = "barrier_hit_25"
seeds = 1
[[sweep]]
name = "speed"
keys = ["speed"]
values = [15.0, 25.0]
[[sweep]]
name = "run_up"
keys = ["run_up", "limit"]
values = [10.0, 30.0]
"#;

    #[test]
    fn the_cells_are_every_combination_of_the_sweeps() {
        let c = Campaign::parse(TWO_BY_TWO, "t.toml", "t").unwrap();
        let cells = c.cells();
        let labels: Vec<String> = cells.iter().map(|x| c.label(x)).collect();
        assert_eq!(labels, ["speed=15 run_up=10", "speed=15 run_up=30", "speed=25 run_up=10", "speed=25 run_up=30"]);
        assert_eq!(cells[3].set, [("speed".to_string(), 25.0), ("run_up".into(), 30.0), ("limit".into(), 30.0)]);
        assert!(Campaign::parse(TWO_BY_TWO, "t.toml", "u").is_err());
        assert!(Campaign::parse(&TWO_BY_TWO.replace("seeds = 1", "seeds = 1\nincidents = [\"crash\"]"), "t.toml", "t").is_err());
    }

    #[test]
    fn every_campaign_in_data_loads_and_takes_its_keys() {
        let all = all(&data()).unwrap();
        assert!(!all.is_empty());
        for (path, c) in all {
            let sc = super::super::find_in(&data(), &c.scenario).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
            let keys: Vec<(String, f64)> = c.sweeps.iter().flat_map(|s| s.keys.iter().map(|k| (k.clone(), 0.0))).collect();
            runner::check_set(&[sc], &keys).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
            assert!(sc.spec.is_none_or(|l| l.spec.suite == "campaign"), "{}: {} is in the {:?} suite", c.name, sc.name, sc.spec.map(|l| &l.spec.suite));
        }
    }

    fn behaviour(cell: &str, seed: u64, clean: bool, lap: f64) -> Behaviour {
        Behaviour {
            campaign: "t".into(),
            scenario: "s".into(),
            cell: cell.into(),
            seed,
            set: Vec::new(),
            result: "pass".into(),
            clean,
            incidents: u32::from(!clean),
            first_incident: (!clean).then(|| (12.5, "spin".to_string())),
            sim_s: 1.0,
            laps: 1,
            valid_laps: 1,
            best_lap_s: Some(lap),
            spins: u32::from(!clean),
            offs: 0,
            off_s: 0.0,
            barrier_hits: 0,
            marshal_resets: 0,
            invalidations: 0,
            peak_slip_deg: Some(3.0),
            peak_yaw_rate_deg_s: None,
            peak_lat_g: None,
            peak_offset_m: None,
            distance_m: None,
            metrics: Vec::new(),
            failed: Vec::new(),
            trace: String::new(),
            repro: String::new(),
        }
    }

    #[test]
    fn the_limit_is_the_last_clean_value_before_the_first_incident() {
        let c = Campaign::parse(&TWO_BY_TWO.replace("[15.0, 25.0]", "[15.0, 20.0, 25.0]"), "t.toml", "t").unwrap();
        let cells = c.cells();
        let runs: Vec<Behaviour> = cells.iter().map(|x| c.label(x)).map(|l| behaviour(&l, 1, !(l.starts_with("speed=20 run_up=30") || l.starts_with("speed=25")), 100.0)).collect();
        let sums = summaries(&c, &cells, &runs);
        let l = limits(&c, &cells, &sums, &runs);
        assert_eq!(l, ["speed at run_up=10: clean through 20, first incident at 25: seed 1 spin at 12.5 s", "speed at run_up=30: clean through 15, first incident at 20: seed 1 spin at 12.5 s"]);
    }

    #[test]
    fn compare_lists_only_the_cells_that_moved() {
        let base = vec![behaviour("a=1", 1, true, 100.0), behaviour("a=2", 1, true, 99.0)];
        let mut now = base.clone();
        assert_eq!(compare(&base, &now), ("every cell identical\n".to_string(), 0));
        now[1] = behaviour("a=2", 1, false, 98.5);
        let (table, n) = compare(&base, &now);
        assert_eq!(n, 1);
        assert!(table.contains("| a=2 | 1/1 -> 0/1 | 0 -> 1 | 0 | 99.000 -> 98.500 | 3.000 |"), "{table}");
        assert!(!table.contains("| a=1 |"));
    }

    #[test]
    fn a_campaign_run_reproduces_from_its_command() {
        let sc = super::super::find_in(&data(), "barrier_hit_25").unwrap();
        let c = Campaign::parse(&TWO_BY_TWO.replace("values = [15.0, 25.0]", "values = [20.0]").replace("values = [10.0, 30.0]", "values = [20.0]"), "t.toml", "t").unwrap();
        let cell = &c.cells()[0];
        let job = Job { scenario: sc, seed: 2, params: Params::of(sc, &cell.set) };
        let a = runner::run_one(&job, &data());
        let b = runner::run_one(&Job { params: Params::of(sc, &[("speed".into(), 20.0), ("run_up".into(), 20.0), ("limit".into(), 20.0)]), ..job.clone() }, &data());
        let trace = Path::new("t.trace");
        let (ba, bb) = (Behaviour::of(&c, cell, &a, trace), Behaviour::of(&c, cell, &b, trace));
        assert_eq!(ba, bb);
        assert_eq!(ba.barrier_hits, 1);
        assert_eq!(ba.repro, "cargo run --release -p apex-drive -- scenario barrier_hit_25 --seed 2 --set speed=20 --set run_up=20 --set limit=20");
    }
}
