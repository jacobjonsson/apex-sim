mod base;
mod compare;
pub(crate) mod trajectory;

use compare::{Class, Row, Sheet, Side};
use serde_json::{Value, json};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, Stdio};
use std::time::Instant;

pub(crate) const USAGE: &str = "usage: cargo xtask ab BASE_REF [RUN ...] [--repeats N] [--profile release|fast-release] [--out DIR] [-- ARGS...]
       cargo xtask ab --clean

Runs the same commands on BASE_REF (any git commit, branch or tag; HEAD
compares the last commit with your uncommitted changes) and on the working
tree, and prints before -> after tables, also written as Markdown ready
for an issue's closing comment to out/ab/<id>/ab.md, with ab.json beside
it (out/ab/latest names the newest). Exits 1 when a build or a run could
not produce numbers; differences alone do not fail it (read `flagged` in
ab.json).

RUN (default: lap preview):
  lap[:LAPS]          drive lap LAPS (3): lap and sector times, validity, checks
  preview[:SECONDS]   drive preview SECONDS (10) --shots: fps, GPU per pass,
                      FFB and input latency, physics, audio; each shot pair
                      diffed (base | now | heat map, one PNG each)
  bench[:SECONDS]     drive bench SECONDS (8) --skies june: per preset
  perf                verify --perf's perf previews (preview 12),
                      3 repeats unless --repeats
  scenario[:NAMES]    drive scenario NAMES (all): each scenario and seed's
                      result, checks, marks
  chassis-rig         chassis-rig's printed numbers, line by line
  tire-rig            tire-rig's printed numbers, line by line
  parking             ffb-replay parking's printed numbers, line by line
  trajectory[:LAPS]   the base's robot drives LAPS (1) with --record; both
                      sides replay that tape (the same inputs, step for
                      step) with --trajectory, and the runs are compared
                      step by step: position, attitude, velocities, tire
                      loads, forces and slips, suspension, steering torque,
                      powertrain. The first step that differs at all, the
                      first beyond a channel's tolerance, every channel's
                      delta there, and per channel where it first moved
  fixtures[:NAMES]    drive fixtures NAMES (all) --twice: the visual
                      regression scenes, every buffer (beauty, depth,
                      normals, albedo, material, shadow, occlusion,
                      object) compared by shots fixtures against the
                      base's own second run as the noise floor; each
                      image that moved as base | now | heat map with a
                      mask, its PSNR and SSIM, and per scene the
                      suspected render pass

Options:
  --repeats N         timed runs (preview, bench, perf) N times on each side,
                      alternating base, now, base, now; medians and spread
  --profile P         release (default: timing numbers mean something) or
                      fast-release (quicker builds, same physics)
  --out DIR           write here instead of out/ab/<date>-<time>-<sha>
  --clean             remove every cached base build, then exit
  -- ARGS...          appended to every run's command, e.g.
                      `-- --track zandvoort`, `-- --seeds 3`

Judging: lap, scenario and rig numbers are deterministic, so any change is
flagged; timing numbers are flagged beyond the perf gate's noise tolerance
(tools/xtask/src/perf.rs) as better or worse; wall time and counts are
shown, never flagged. Use --repeats 3 for timing: one run is noisier than
the tolerances assume.

Base builds are cached per commit in %LOCALAPPDATA%\\apex-sim\\ab\\<sha>
(APEX_AB_DIR overrides), shared by every worktree: a copy of the commit's
files (no .git; your checkouts, index and branches are never touched) with
its own target/. Built once per commit and profile, then reused.

Never runs drive's driving mode, menu, calibrate or ffb-spike.";

#[derive(Debug, Default)]
struct Options {
    base_ref: String,
    runs: Vec<RunSpec>,
    repeats: Option<usize>,
    profile: String,
    out: Option<PathBuf>,
    clean: bool,
    extra: Vec<String>,
}

const UNSAFE_ARGS: [&str; 4] = ["menu", "ffb-spike", "drive", "calibrate"];

impl Options {
    fn parse(args: &[String]) -> Result<Self, String> {
        let mut o = Self { profile: "release".into(), ..Self::default() };
        let (ours, extra) = match args.iter().position(|a| a == "--") {
            Some(k) => (&args[..k], &args[k + 1..]),
            None => (args, &args[args.len()..]),
        };
        o.extra = extra.to_vec();
        if let Some(bad) = o.extra.iter().find(|a| UNSAFE_ARGS.iter().any(|u| a.as_str() == *u || (*u == "calibrate" && a.starts_with("calibrate")))) {
            return Err(format!("{bad:?} after --: the A/B never runs the driving mode, menu, calibrate or ffb-spike"));
        }
        let mut it = ours.iter();
        let mut positional = Vec::new();
        while let Some(a) = it.next() {
            let mut value = |what: &str| it.next().filter(|v| !v.starts_with("--")).cloned().ok_or(format!("{a} needs {what}"));
            match a.as_str() {
                "--repeats" => o.repeats = Some(value("a count")?.parse().ok().filter(|&n| n >= 1).ok_or("--repeats: expected 1 or more")?),
                "--profile" => {
                    let p = value("release or fast-release")?;
                    if p != "release" && p != "fast-release" {
                        return Err(format!("--profile {p:?}: release or fast-release"));
                    }
                    o.profile = p;
                }
                "--out" => o.out = Some(PathBuf::from(value("a directory")?)),
                "--clean" => o.clean = true,
                other if other.starts_with('-') => return Err(format!("unknown option {other:?}")),
                other => positional.push(other.to_string()),
            }
        }
        if o.clean {
            if !positional.is_empty() {
                return Err("--clean takes nothing else".into());
            }
            return Ok(o);
        }
        let mut positional = positional.into_iter();
        o.base_ref = positional.next().ok_or("give the base: a commit, branch or tag (e.g. main, HEAD, 5a7310b)")?;
        o.runs = positional.map(|r| RunSpec::parse(&r)).collect::<Result<_, _>>()?;
        if o.runs.is_empty() {
            o.runs = vec![RunSpec::parse("lap")?, RunSpec::parse("preview")?];
        }
        let mut names: Vec<String> = o.runs.iter().map(RunSpec::dir_name).collect();
        names.sort();
        if let Some(w) = names.windows(2).find(|w| w[0] == w[1]) {
            return Err(format!("run {:?} given twice", w[0]));
        }
        Ok(o)
    }

    fn repeats(&self, run: &RunSpec) -> usize {
        match (run.kind.timed(), self.repeats) {
            (false, _) => 1,
            (true, Some(n)) => n,
            (true, None) if run.kind == Kind::Perf => 3,
            (true, None) => 1,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Kind {
    Lap,
    Preview,
    Bench,
    Perf,
    Scenario,
    ChassisRig,
    TireRig,
    Parking,
    Trajectory,
    Fixtures,
}

impl Kind {
    fn timed(self) -> bool {
        matches!(self, Self::Preview | Self::Bench | Self::Perf)
    }

    fn summary(self) -> bool {
        matches!(self, Self::Lap | Self::Preview | Self::Bench | Self::Perf)
    }

    fn bin(self) -> base::Bin {
        match self {
            Self::ChassisRig => ("apex-chassis-rig", "chassis-rig"),
            Self::TireRig => ("apex-tire-rig", "tire-rig"),
            Self::Parking => ("apex-ffb-replay", "ffb-replay"),
            _ => ("apex-drive", "drive"),
        }
    }
}

#[derive(Debug, Clone)]
struct RunSpec {
    kind: Kind,
    param: String,
}

impl RunSpec {
    fn parse(s: &str) -> Result<Self, String> {
        let (name, param) = match s.split_once(':') {
            Some((n, p)) => (n, Some(p.trim().to_string())),
            None => (s, None),
        };
        let number = |default: &str, integer: bool| -> Result<String, String> {
            let p = param.clone().unwrap_or_else(|| default.to_string());
            let ok = if integer { p.parse::<u32>().is_ok_and(|n| n >= 1) } else { p.parse::<f64>().is_ok_and(|x| x.is_finite() && x > 0.0) };
            if ok { Ok(p) } else { Err(format!("{s}: expected {name}:{}", if integer { "N (1 or more)" } else { "SECONDS" })) }
        };
        let none = |kind: Kind| if param.is_some() { Err(format!("{s}: {name} takes no :parameter")) } else { Ok(Self { kind, param: String::new() }) };
        match name {
            "lap" => Ok(Self { kind: Kind::Lap, param: number("3", true)? }),
            "preview" => Ok(Self { kind: Kind::Preview, param: number("10", false)? }),
            "bench" => Ok(Self { kind: Kind::Bench, param: number(crate::perf::BENCH_SECONDS, false)? }),
            "perf" => none(Kind::Perf),
            "scenario" => {
                let p = param.clone().unwrap_or_else(|| "all".into());
                if p.is_empty() || p.starts_with('-') || p == "list" {
                    return Err(format!("{s}: scenario:NAME[,NAME] or scenario:all"));
                }
                Ok(Self { kind: Kind::Scenario, param: p })
            }
            "chassis-rig" => none(Kind::ChassisRig),
            "tire-rig" => none(Kind::TireRig),
            "trajectory" => Ok(Self { kind: Kind::Trajectory, param: number("1", true)? }),
            "fixtures" => {
                let p = param.clone().unwrap_or_else(|| "all".into());
                if p.is_empty() || p.starts_with('-') || p == "list" {
                    return Err(format!("{s}: fixtures:NAME[,NAME] or fixtures:all"));
                }
                Ok(Self { kind: Kind::Fixtures, param: p })
            }
            "parking" | "ffb-replay" => match param.as_deref() {
                None | Some("parking") => Ok(Self { kind: Kind::Parking, param: String::new() }),
                Some(_) => Err(format!("{s}: only ffb-replay's parking sweep runs here")),
            },
            other => Err(format!("unknown run {other:?} (lap, preview, bench, perf, scenario, chassis-rig, tire-rig, parking, trajectory, fixtures)")),
        }
    }

    fn name(&self) -> String {
        let base = match self.kind {
            Kind::Lap => "lap",
            Kind::Preview => "preview",
            Kind::Bench => "bench",
            Kind::Perf => "perf",
            Kind::Scenario => "scenario",
            Kind::ChassisRig => "chassis-rig",
            Kind::TireRig => "tire-rig",
            Kind::Parking => "parking",
            Kind::Trajectory => "trajectory",
            Kind::Fixtures => "fixtures",
        };
        if self.param.is_empty() { base.into() } else { format!("{base}:{}", self.param) }
    }

    fn dir_name(&self) -> String {
        self.name().chars().map(|c| if c.is_ascii_alphanumeric() || c == '-' || c == '_' || c == '.' { c } else { '-' }).collect()
    }

    fn args(&self, files: &Files, summary: bool, extra: &[String]) -> Vec<String> {
        let s = |x: &str| x.to_string();
        let p = |x: &Path| x.display().to_string();
        let mut a: Vec<String> = match self.kind {
            Kind::Lap => vec![s("lap"), self.param.clone()],
            Kind::Preview => vec![s("preview"), self.param.clone(), s("--shots"), p(&files.shots), s("--volume"), s("0")],
            Kind::Bench => {
                let mut a = vec![s("bench"), self.param.clone()];
                if !extra.iter().any(|x| ["--skies", "--date", "--time", "--sun"].contains(&x.as_str())) {
                    a.extend([s("--skies"), s("june")]);
                }
                a
            }
            Kind::Perf => vec![s("preview"), s(crate::perf::PERF_SECONDS), s("--volume"), s("0")],
            Kind::Scenario => vec![s("scenario"), self.param.clone(), s("--trace"), p(&files.trace)],
            Kind::ChassisRig | Kind::TireRig => Vec::new(),
            Kind::Parking => vec![s("parking")],
            Kind::Trajectory => vec![s("lap"), self.param.clone(), s("--record"), p(&files.tape)],
            Kind::Fixtures => vec![s("fixtures"), self.param.clone(), s("--out"), p(&files.shots), s("--twice")],
        };
        if summary && self.kind.summary() {
            a.extend([s("--summary"), p(&files.summary)]);
        }
        a.extend(extra.iter().cloned());
        a
    }
}

#[derive(Debug)]
struct Files {
    log: PathBuf,
    summary: PathBuf,
    shots: PathBuf,
    trace: PathBuf,
    tape: PathBuf,
    trajectory: PathBuf,
    replay_log: PathBuf,
}

impl Files {
    fn of(dir: &Path, side: Side, rep: usize) -> Self {
        let stem = format!("{}-{rep}", side.name());
        Self { log: dir.join(format!("{stem}.log")), summary: dir.join(format!("{stem}.json")), shots: dir.join(format!("{stem}-shots")), trace: dir.join(format!("{stem}-trace")), tape: dir.join("inputs.replay"), trajectory: dir.join(format!("{}.traj", side.name())), replay_log: dir.join(format!("{}-replay.log", side.name())) }
    }
}

#[derive(Debug)]
struct Attempt {
    ok: bool,
    log: PathBuf,
    doc: Option<Value>,
    jsonl: Option<String>,
    no_summary: bool,
    error: Option<String>,
    shots: Option<PathBuf>,
    seconds: f64,
}

fn exec(exe: &Path, cwd: &Path, args: &[String], log: &Path) -> Result<bool, String> {
    let file = fs::File::create(log).map_err(|e| format!("{}: {e}", log.display()))?;
    let err = file.try_clone().map_err(|e| e.to_string())?;
    let status = Command::new(exe).args(args).current_dir(cwd).stdin(Stdio::null()).stdout(file).stderr(err).status().map_err(|e| format!("cannot run {}: {e}", exe.display()))?;
    Ok(status.success())
}

fn refusal(log: &str) -> Option<String> {
    crate::read_log(log).into_iter().find(|l| {
        let l = l.to_lowercase();
        l.contains("unknown option") || l.contains("unknown command") || l.contains("unexpected argument") || l.contains("unknown run") || l.contains("no scenario")
    })
}

struct SideSetup<'a> {
    side: Side,
    cwd: &'a Path,
    bins: &'a std::collections::BTreeMap<String, PathBuf>,
}

fn attempt(spec: &RunSpec, s: &SideSetup, dir: &Path, rep: usize, extra: &[String]) -> Attempt {
    let files = Files::of(dir, s.side, rep);
    let _ = fs::remove_file(&files.summary);
    let _ = fs::remove_dir_all(&files.shots);
    let _ = fs::remove_dir_all(&files.trace);
    let t0 = Instant::now();
    let Some(exe) = s.bins.get(spec.kind.bin().1) else {
        return Attempt { ok: false, log: files.log, doc: None, jsonl: None, no_summary: false, error: Some(format!("no {} built", spec.kind.bin().1)), shots: None, seconds: 0.0 };
    };
    let run = |summary: bool| exec(exe, s.cwd, &spec.args(&files, summary, extra), &files.log);
    let mut ok = match run(true) {
        Ok(ok) => ok,
        Err(e) => return Attempt { ok: false, log: files.log, doc: None, jsonl: None, no_summary: false, error: Some(e), shots: None, seconds: 0.0 },
    };
    let read_doc = || fs::read_to_string(&files.summary).ok().and_then(|t| serde_json::from_str::<Value>(&t).ok());
    let mut doc = read_doc();
    let mut no_summary = false;
    let log = files.log.to_string_lossy().to_string();
    if spec.kind.summary() && doc.is_none() && !ok && refusal(&log).is_some_and(|l| l.contains("--summary")) {
        no_summary = true;
        ok = run(false).unwrap_or(false);
        doc = None;
    }
    let jsonl = (spec.kind == Kind::Scenario).then(|| fs::read_to_string(files.trace.join("summary.jsonl")).ok()).flatten();
    let measured = doc.is_some() || jsonl.is_some();
    let error = if measured || ok {
        None
    } else {
        refusal(&log).map(|l| format!("{} refused it: {}", s.side.name(), l.trim()))
    };
    let shots = (matches!(spec.kind, Kind::Preview | Kind::Fixtures) && files.shots.is_dir()).then_some(files.shots);
    Attempt { ok, log: files.log, doc, jsonl, no_summary, error, shots, seconds: t0.elapsed().as_secs_f64() }
}

#[derive(Debug)]
struct ShotDiff {
    name: String,
    mean: f64,
    max: f64,
    changed_pct: f64,
    noise_pct: Option<f64>,
    image: PathBuf,
    error: Option<String>,
    judged: Option<bool>,
}

impl ShotDiff {
    fn beyond_noise(&self) -> bool {
        self.error.is_some() || self.judged.unwrap_or_else(|| self.changed_pct > self.noise_pct.map_or(0.0, |n| 2.0 * n + 0.01))
    }
}

fn compare_fixtures(shots_exe: &Path, base: &Path, now: &Path, out: &Path) -> (Vec<ShotDiff>, Vec<String>) {
    let _ = fs::remove_dir_all(out);
    let noise = base.join("twice");
    let mut cmd = Command::new(shots_exe);
    cmd.arg("fixtures").arg(base).arg(now).arg(out);
    if noise.join("manifest.json").is_file() {
        cmd.arg("--noise").arg(&noise);
    }
    let ran = cmd.stdin(Stdio::null()).output();
    let report = fs::read_to_string(out.join("report.json")).ok().and_then(|t| serde_json::from_str::<Value>(&t).ok());
    let Some(r) = report else {
        let why = match ran {
            Ok(o) => String::from_utf8_lossy(&o.stderr).trim().to_string(),
            Err(e) => e.to_string(),
        };
        return (Vec::new(), vec![format!("fixtures: no comparison: {why}")]);
    };
    let images = r["images"].as_array().cloned().unwrap_or_default();
    let identical = images.iter().filter(|i| i["verdict"] == "identical").count();
    let mut notes = vec![format!(
        "fixtures: {} images, {identical} identical bit for bit, {} within the base's own run-to-run noise, {} changed (shots fixtures: {})",
        images.len(),
        images.iter().filter(|i| i["verdict"] == "within noise").count(),
        r["changed"].as_u64().unwrap_or(0),
        out.join("report.md").display()
    )];
    notes.extend(r["notes"].as_array().into_iter().flatten().filter_map(|n| n.as_str()).map(|n| format!("fixtures: {n}")));
    for s in r["scenes"].as_array().into_iter().flatten().filter(|s| s["changed"].as_array().is_some_and(|c| !c.is_empty())) {
        let changed: Vec<&str> = s["changed"].as_array().into_iter().flatten().filter_map(Value::as_str).collect();
        notes.push(format!(
            "fixtures: {} changed {}; suspected pass: {}: {}",
            s["scene"].as_str().unwrap_or_default(),
            changed.join(", "),
            s["suspect"]["buffer"].as_str().unwrap_or("?"),
            s["suspect"]["pass"].as_str().unwrap_or("?")
        ));
    }
    let unpaired: Vec<&str> = r["unpaired"].as_array().into_iter().flatten().filter_map(Value::as_str).collect();
    if !unpaired.is_empty() {
        notes.push(format!("fixtures: unpaired: {}", unpaired.join(", ")));
    }
    let pct = |v: &Value| v.as_f64().map(|x| 100.0 * x);
    let mut diffs: Vec<ShotDiff> = images
        .iter()
        .filter(|i| i["verdict"] != "identical")
        .map(|i| ShotDiff {
            name: format!("{}/{}", i["scene"].as_str().unwrap_or_default(), i["buffer"].as_str().unwrap_or_default()),
            mean: i["metrics"]["mean"].as_f64().unwrap_or(f64::NAN),
            max: i["metrics"]["max"].as_f64().unwrap_or(f64::NAN),
            changed_pct: pct(&i["metrics"]["changed_share"]).unwrap_or(f64::NAN),
            noise_pct: pct(&i["noise"]["changed_share"]),
            image: out.join(i["image"].as_str().unwrap_or_default()),
            error: None,
            judged: Some(i["verdict"] == "changed"),
        })
        .collect();
    diffs.sort_by(|a, b| b.beyond_noise().cmp(&a.beyond_noise()).then(b.changed_pct.total_cmp(&a.changed_pct)));
    (diffs, notes)
}

fn diff_shots(shots_exe: &Path, base: &Path, now: &Path, out: &Path) -> (Vec<ShotDiff>, Vec<String>) {
    let pngs = |d: &Path| -> Vec<String> {
        let mut v: Vec<String> = fs::read_dir(d).into_iter().flatten().flatten().map(|e| e.file_name().to_string_lossy().to_string()).filter(|n| n.ends_with(".png")).collect();
        v.sort();
        v
    };
    let (b, n) = (pngs(base), pngs(now));
    let mut lonely: Vec<String> = b.iter().filter(|x| !n.contains(x)).map(|x| format!("{x} (base only)")).collect();
    lonely.extend(n.iter().filter(|x| !b.contains(x)).map(|x| format!("{x} (now only)")));
    let _ = fs::create_dir_all(out);
    let mut diffs: Vec<ShotDiff> = b
        .iter()
        .filter(|x| n.contains(x))
        .map(|name| {
            let image = out.join(name);
            let res = Command::new(shots_exe).arg("diff").arg(base.join(name)).arg(now.join(name)).arg(&image).arg("--side").stdin(Stdio::null()).output();
            let mut d = ShotDiff { name: name.clone(), mean: f64::NAN, max: f64::NAN, changed_pct: f64::NAN, noise_pct: None, image, error: None, judged: None };
            match res {
                Ok(o) if o.status.success() => {
                    let text = String::from_utf8_lossy(&o.stdout).to_string();
                    for l in text.lines() {
                        let (_, nums, _) = compare::split_numbers(l);
                        if l.starts_with("mean abs difference") && nums.len() >= 3 {
                            d.mean = nums[0];
                            d.max = nums[2];
                        } else if l.starts_with("changed") && nums.len() >= 4 {
                            d.changed_pct = nums[3];
                        }
                    }
                }
                Ok(o) => d.error = Some(String::from_utf8_lossy(&o.stderr).trim().to_string()),
                Err(e) => d.error = Some(e.to_string()),
            }
            d
        })
        .collect();
    diffs.sort_by(|a, b| b.changed_pct.total_cmp(&a.changed_pct).then(b.mean.total_cmp(&a.mean)));
    (diffs, lonely)
}

#[derive(Debug)]
struct Outcome {
    spec: RunSpec,
    command: String,
    repeats: usize,
    mode: &'static str,
    status: (String, String),
    rows: Vec<Row>,
    only: (Vec<String>, Vec<String>),
    shots: Vec<ShotDiff>,
    shots_lonely: Vec<String>,
    notes: Vec<String>,
    error: Option<String>,
    logs: Vec<PathBuf>,
    seconds: f64,
    trajectory: Option<apex_core::trajectory::Divergence>,
}

impl Outcome {
    fn flagged(&self) -> usize {
        self.rows.iter().filter(|r| r.flag.flagged()).count() + self.trajectory.as_ref().map_or(0, trajectory::flagged)
    }
}

fn status(a: &[Attempt], kind: Kind) -> String {
    if let Some(e) = a.iter().find_map(|a| a.error.as_ref()) {
        return format!("error: {e}");
    }
    let docs: Vec<&Value> = a.iter().filter_map(|a| a.doc.as_ref()).collect();
    if !docs.is_empty() && docs.len() == a.len() {
        let failures: Vec<String> = docs.iter().filter(|d| d["pass"] != true).map(|d| d["failure"].as_str().unwrap_or("failed").lines().next().unwrap_or("").to_string()).collect();
        return match failures.first() {
            None => "pass".into(),
            Some(f) => format!("FAIL ({} of {}): {f}", failures.len(), docs.len()),
        };
    }
    let failed = a.iter().filter(|a| !a.ok).count();
    match (failed, kind) {
        (0, _) => "pass".into(),
        (_, Kind::Scenario) => "FAIL: a scenario failed its checks".into(),
        (n, _) => format!("FAIL: exit code non-zero ({n} of {})", a.len()),
    }
}

fn run_one(spec: &RunSpec, o: &Options, sides: &[SideSetup; 2], dir: &Path, shots_exe: Option<&Path>) -> Outcome {
    if spec.kind == Kind::Trajectory {
        return run_trajectory(spec, o, sides, dir);
    }
    let t0 = Instant::now();
    let _ = fs::create_dir_all(dir);
    let reps = o.repeats(spec);
    let mut tries: [Vec<Attempt>; 2] = [Vec::new(), Vec::new()];
    'reps: for rep in 1..=reps {
        for (k, s) in sides.iter().enumerate() {
            print!("    {} {}/{reps} ... ", s.side.name(), rep);
            use std::io::Write;
            let _ = std::io::stdout().flush();
            let a = attempt(spec, s, dir, rep, &o.extra);
            println!("{} in {:.0} s", if a.error.is_some() { "error" } else if a.ok { "ok" } else { "failed" }, a.seconds);
            let stop = a.error.is_some();
            tries[k].push(a);
            if stop {
                break 'reps;
            }
        }
    }
    let [base, now] = tries;
    let files = Files::of(dir, Side::Now, 1);
    let command = format!("{} {}", spec.kind.bin().1, spec.args(&files, true, &o.extra).join(" ")).trim().replace(&dir.display().to_string(), "<dir>");
    let mut out = Outcome {
        spec: spec.clone(),
        command,
        repeats: reps,
        mode: "summary",
        status: (status(&base, spec.kind), status(&now, spec.kind)),
        rows: Vec::new(),
        only: (Vec::new(), Vec::new()),
        shots: Vec::new(),
        shots_lonely: Vec::new(),
        notes: Vec::new(),
        error: None,
        logs: base.iter().chain(&now).map(|a| a.log.clone()).collect(),
        seconds: 0.0,
        trajectory: None,
    };
    let errors: Vec<String> = base.iter().chain(&now).filter_map(|a| a.error.clone()).collect();
    if !errors.is_empty() || base.is_empty() || now.len() != base.len() {
        out.error = Some(if errors.is_empty() { "a side did not run".into() } else { errors.join("; ") });
        out.seconds = t0.elapsed().as_secs_f64();
        return out;
    }
    if base.iter().any(|a| a.no_summary) {
        out.notes.push("the base predates `--summary`: compared what both sides printed instead".into());
    }
    let structured = base.iter().chain(&now).all(|a| a.doc.is_some() || a.jsonl.is_some());
    let mut sheet = Sheet::default();
    if spec.kind == Kind::Fixtures {
        out.mode = "fixtures";
    } else if structured {
        for (side, tries) in [(Side::Base, &base), (Side::Now, &now)] {
            for a in tries.iter() {
                let entries = match (spec.kind, &a.doc, &a.jsonl) {
                    (Kind::Lap, Some(d), _) => compare::lap_entries(d),
                    (Kind::Preview, Some(d), _) => compare::preview_entries(d),
                    (Kind::Bench, Some(d), _) => compare::bench_entries(d),
                    (Kind::Perf, Some(d), _) => compare::perf_entries(d),
                    (Kind::Scenario, _, Some(j)) => compare::scenario_entries(j),
                    _ => Vec::new(),
                };
                sheet.push(side, entries);
            }
        }
    } else {
        out.mode = "text";
        let class = if spec.kind.timed() { Class::Info } else { Class::Exact };
        let mut keys: [Vec<(String, String)>; 2] = [Vec::new(), Vec::new()];
        for (k, (side, tries)) in [(Side::Base, &base), (Side::Now, &now)].into_iter().enumerate() {
            for a in tries.iter() {
                let text = fs::read_to_string(&a.log).unwrap_or_default();
                let (entries, lines) = compare::text_entries(&text, class);
                sheet.push(side, entries);
                if keys[k].is_empty() {
                    keys[k] = lines;
                }
            }
        }
        out.only = compare::unmatched(&keys[0], &keys[1]);
        if spec.kind.timed() {
            out.notes.push("printed numbers of a timed run: shown, not judged".into());
        }
    }
    out.rows = sheet.rows();
    if let (Kind::Fixtures, Some(exe), Some(b), Some(n)) = (spec.kind, shots_exe, base.first().and_then(|a| a.shots.as_ref()), now.first().and_then(|a| a.shots.as_ref())) {
        let (diffs, notes) = compare_fixtures(exe, b, n, &dir.join("fixtures"));
        out.shots = diffs;
        out.notes.extend(notes);
    } else if let (Some(exe), Some(b), Some(n)) = (shots_exe, base.first().and_then(|a| a.shots.as_ref()), now.first().and_then(|a| a.shots.as_ref())) {
        let (mut diffs, lonely) = diff_shots(exe, b, n, &dir.join("shots"));
        if let Some(b2) = base.get(1).and_then(|a| a.shots.as_ref()) {
            let (noise, _) = diff_shots(exe, b, b2, &dir.join("shots").join("base-vs-base"));
            for d in &mut diffs {
                d.noise_pct = noise.iter().find(|x| x.name == d.name && x.error.is_none()).map(|x| x.changed_pct);
            }
            diffs.sort_by(|a, b| b.beyond_noise().cmp(&a.beyond_noise()).then(b.changed_pct.total_cmp(&a.changed_pct)));
        }
        out.shots = diffs;
        out.shots_lonely = lonely;
    }
    out.seconds = t0.elapsed().as_secs_f64();
    out
}

fn run_trajectory(spec: &RunSpec, o: &Options, sides: &[SideSetup; 2], dir: &Path) -> Outcome {
    use std::io::Write;
    let t0 = Instant::now();
    let _ = fs::create_dir_all(dir);
    let files = Files::of(dir, Side::Base, 1);
    let record = spec.args(&files, false, &o.extra);
    let mut out = Outcome {
        spec: spec.clone(),
        command: format!("drive {}, then on each side drive replay <dir>/inputs.replay --headless --trajectory <dir>/<side>.traj", record.join(" ")).replace(&dir.display().to_string(), "<dir>"),
        repeats: 1,
        mode: "trajectory",
        status: (String::new(), String::new()),
        rows: Vec::new(),
        only: (Vec::new(), Vec::new()),
        shots: Vec::new(),
        shots_lonely: Vec::new(),
        notes: Vec::new(),
        error: None,
        logs: vec![files.log.clone()],
        seconds: 0.0,
        trajectory: None,
    };
    let fail = |mut out: Outcome, e: String| {
        out.error = Some(e);
        out.seconds = t0.elapsed().as_secs_f64();
        out
    };
    let Some(exe) = sides[0].bins.get("drive") else { return fail(out, "no drive built on the base".into()) };
    let _ = fs::remove_file(&files.tape);
    print!("    base records lap {} ... ", spec.param);
    let _ = std::io::stdout().flush();
    let recorded = exec(exe, sides[0].cwd, &record, &files.log);
    println!("{}", if files.tape.is_file() { "ok" } else { "no tape" });
    match recorded {
        Err(e) => return fail(out, e),
        Ok(ok) if !files.tape.is_file() => return fail(out, format!("the base's lap wrote no tape (exit {})", if ok { "0" } else { "non-zero" })),
        Ok(false) => out.notes.push("the base's recorded lap exited non-zero (its checks); its tape is replayed anyway".into()),
        Ok(true) => {}
    }
    let mut verdicts = Vec::new();
    for s in sides {
        let f = Files::of(dir, s.side, 1);
        let _ = fs::remove_file(&f.trajectory);
        out.logs.push(f.replay_log.clone());
        let Some(exe) = s.bins.get("drive") else { return fail(out, format!("no drive built on {}", s.side.name())) };
        let args: Vec<String> = vec!["replay".into(), files.tape.display().to_string(), "--headless".into(), "--trajectory".into(), f.trajectory.display().to_string()];
        print!("    {} replays it ... ", s.side.name());
        let _ = std::io::stdout().flush();
        let ran = exec(exe, s.cwd, &args, &f.replay_log);
        let log = f.replay_log.to_string_lossy().to_string();
        println!("{}", if f.trajectory.is_file() { "ok" } else { "no trajectory" });
        if let Err(e) = ran {
            return fail(out, e);
        }
        if !f.trajectory.is_file() {
            let why = match refusal(&log) {
                Some(l) if l.contains("--trajectory") => format!("{} predates `drive replay --trajectory`", s.side.name()),
                Some(l) => format!("{} refused it: {}", s.side.name(), l.trim()),
                None => format!("{} wrote no trajectory", s.side.name()),
            };
            return fail(out, why);
        }
        verdicts.push(trajectory::replay_verdict(&log));
    }
    out.status = (verdicts[0].clone(), verdicts[1].clone());
    match trajectory::compare_files(&Files::of(dir, Side::Base, 1).trajectory, &Files::of(dir, Side::Now, 1).trajectory) {
        Ok(d) => out.trajectory = Some(d),
        Err(e) => return fail(out, e),
    }
    out.seconds = t0.elapsed().as_secs_f64();
    out
}

fn utc_now() -> (String, String) {
    let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs()) % 86_400;
    (crate::perf::today(), format!("{:02}:{:02}:{:02}", secs / 3600, secs / 60 % 60, secs % 60))
}

fn short(sha: &str) -> &str {
    &sha[..sha.len().min(7)]
}

pub(crate) fn main(args: &[String]) -> ExitCode {
    if args.iter().any(|a| a == "--help" || a == "-h") && !args.contains(&"--".to_string()) {
        println!("{USAGE}");
        return ExitCode::SUCCESS;
    }
    let o = match Options::parse(args) {
        Ok(o) => o,
        Err(e) => {
            eprintln!("xtask ab: {e}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    let root = crate::root();
    if let Err(e) = std::env::set_current_dir(&root) {
        eprintln!("xtask ab: cannot enter {}: {e}", root.display());
        return ExitCode::FAILURE;
    }
    let cache = base::cache_root();
    if o.clean {
        let (gone, failed) = base::clean(&cache);
        println!("ab: removed {} cached base(s) from {}{}", gone.len(), cache.display(), if gone.is_empty() { String::new() } else { format!(": {}", gone.join(", ")) });
        for f in &failed {
            eprintln!("  {f}");
        }
        return if failed.is_empty() { ExitCode::SUCCESS } else { ExitCode::FAILURE };
    }
    match ab(&o, &root, &cache) {
        Ok(code) => code,
        Err(e) => {
            eprintln!("xtask ab: {e}");
            ExitCode::FAILURE
        }
    }
}

fn ab(o: &Options, root: &Path, cache: &Path) -> Result<ExitCode, String> {
    let started = Instant::now();
    let sha = base::resolve(&o.base_ref)?;
    let (date, time) = utc_now();
    let out = match &o.out {
        Some(d) => root.join(d),
        None => root.join("out/ab").join(format!("{}-{}-{}", date.replace('-', ""), time.replace(':', ""), short(&sha))),
    };
    fs::create_dir_all(&out).map_err(|e| format!("{}: {e}", out.display()))?;
    let git = crate::git_state();
    let runs: Vec<String> = o.runs.iter().map(RunSpec::name).collect();
    println!("ab: {} ({}) -> working tree ({}{}); runs {}; profile {}", o.base_ref, short(&sha), git["head"].as_str().unwrap_or("?"), if git["dirty"] == true { ", uncommitted changes" } else { "" }, runs.join(", "), o.profile);

    let t0 = Instant::now();
    let tree = base::materialize(cache, &sha)?;
    let pruned = base::prune(cache, &base::dir_name(&sha));
    let mut bins: Vec<base::Bin> = o.runs.iter().map(|r| r.kind.bin()).collect();
    bins.sort();
    bins.dedup();
    let missing: Vec<base::Bin> = bins.iter().copied().filter(|b| !base::has_package(&tree.dir, b.0)).collect();
    let base_bins: Vec<base::Bin> = bins.iter().copied().filter(|b| !missing.contains(b)).collect();
    print!("  base   {} ... ", tree.dir.display());
    use std::io::Write;
    let _ = std::io::stdout().flush();
    let (base_built, built_now) = base::build_base(&tree, &o.profile, &base_bins, &out.join("build-base.log"))?;
    let base_build_s = t0.elapsed().as_secs_f64();
    println!("{} in {base_build_s:.0} s", if built_now { "built" } else { "cached" });
    let link = base::link_untracked(&tree.dir, root)?;

    let t1 = Instant::now();
    let mut now_bins = bins.clone();
    let wants_shots = o.runs.iter().any(|r| matches!(r.kind, Kind::Preview | Kind::Fixtures));
    if wants_shots {
        now_bins.push(("apex-shots", "shots"));
    }
    print!("  now    cargo build --profile {} ... ", o.profile);
    let _ = std::io::stdout().flush();
    let now_built = base::build(root, None, &o.profile, &now_bins, &out.join("build-now.log"))?;
    let now_build_s = t1.elapsed().as_secs_f64();
    println!("done in {now_build_s:.0} s");

    let sides = [SideSetup { side: Side::Base, cwd: &tree.dir, bins: &base_built }, SideSetup { side: Side::Now, cwd: root, bins: &now_built }];
    let mut outcomes = Vec::new();
    for spec in &o.runs {
        println!("  {}", spec.name());
        let dir = out.join(spec.dir_name());
        if let Some(m) = missing.iter().find(|b| *b == &spec.kind.bin()) {
            let mut res = run_one(spec, o, &sides, &dir, None);
            res.error = Some(format!("the base ({}) has no package {}", short(&sha), m.0));
            res.rows.clear();
            outcomes.push(res);
            continue;
        }
        outcomes.push(run_one(spec, o, &sides, &dir, now_built.get("shots").map(PathBuf::as_path)));
    }

    let rel = |p: &Path| p.strip_prefix(root).unwrap_or(p).display().to_string().replace('\\', "/");
    let header = Header {
        base_ref: o.base_ref.clone(),
        sha: sha.clone(),
        head: git["head"].as_str().unwrap_or("?").to_string(),
        dirty: git["dirty"] == true,
        profile: o.profile.clone(),
        date: format!("{date} {}", &time[..5]),
        base_build: if built_now { format!("built in {base_build_s:.0} s") } else { "cached".into() },
        extra: o.extra.clone(),
    };
    let md = markdown(&header, &outcomes, &rel);
    let md_path = out.join("ab.md");
    fs::write(&md_path, &md).map_err(|e| format!("{}: {e}", md_path.display()))?;
    let flagged: usize = outcomes.iter().map(Outcome::flagged).sum();
    let errors = outcomes.iter().filter(|r| r.error.is_some()).count();
    let doc = json!({
        "base": { "ref": o.base_ref, "sha": sha, "tree": tree.dir, "tree_written_now": tree.fresh, "built_now": built_now, "build_s": crate::round(base_build_s, 1), "untracked_data": link, "pruned": pruned },
        "now": { "head": git["head"], "branch": git["branch"], "dirty": git["dirty"], "build_s": crate::round(now_build_s, 1) },
        "profile": o.profile,
        "extra_args": o.extra,
        "date": header.date,
        "seconds": crate::round(started.elapsed().as_secs_f64(), 1),
        "flagged": flagged,
        "errors": errors,
        "markdown": rel(&md_path),
        "runs": outcomes.iter().map(|r| run_json(r, &rel)).collect::<Vec<_>>(),
    });
    let json_path = out.join("ab.json");
    fs::write(&json_path, serde_json::to_string_pretty(&doc).unwrap_or_default() + "\n").map_err(|e| format!("{}: {e}", json_path.display()))?;
    let _ = fs::write(root.join("out/ab/latest"), rel(&out) + "\n");
    println!("\n{md}");
    println!("ab: {} flagged, {errors} run(s) without numbers, {:.0} s; {} and {}", flagged, started.elapsed().as_secs_f64(), rel(&md_path), rel(&json_path));
    Ok(if errors == 0 { ExitCode::SUCCESS } else { ExitCode::FAILURE })
}

struct Header {
    base_ref: String,
    sha: String,
    head: String,
    dirty: bool,
    profile: String,
    date: String,
    base_build: String,
    extra: Vec<String>,
}

const MAX_ROWS: usize = 40;

fn markdown(h: &Header, outcomes: &[Outcome], rel: &dyn Fn(&Path) -> String) -> String {
    let flagged: usize = outcomes.iter().map(Outcome::flagged).sum();
    let mut s = format!(
        "## A/B: {} ({}) -> {} ({}{})\n\n",
        h.base_ref,
        short(&h.sha),
        if h.dirty { "working tree" } else { "HEAD" },
        h.head,
        if h.dirty { " + uncommitted changes" } else { "" }
    );
    s += &format!(
        "`cargo xtask ab`, profile `{}`, {} UTC; base {}{}. {flagged} metric(s) flagged: exact numbers (laps, scenarios, rigs) on any change, timing beyond the perf gate's noise tolerance.\n",
        h.profile,
        h.date,
        h.base_build,
        if h.extra.is_empty() { String::new() } else { format!("; extra args `{}`", h.extra.join(" ")) }
    );
    if outcomes.len() > 1 {
        let each: Vec<String> = outcomes
            .iter()
            .map(|r| match &r.error {
                Some(_) => format!("{} not compared", r.spec.name()),
                None => format!("{} {}", r.spec.name(), r.flagged()),
            })
            .collect();
        s += &format!("Flagged per run: {}.\n", each.join(", "));
    }
    for r in outcomes {
        s += &format!("\n### {}: `{}`\n\n", r.spec.name(), r.command);
        if let Some(e) = &r.error {
            s += &format!("Not compared: {e}. Logs: {}\n", r.logs.iter().map(|l| format!("`{}`", rel(l))).collect::<Vec<_>>().join(", "));
            continue;
        }
        let reps = if r.repeats > 1 { format!(", {} runs each side (median, spread in brackets)", r.repeats) } else { String::new() };
        let of = r.trajectory.as_ref().map_or(r.rows.len(), |d| d.channels.len());
        s += &format!("Base: {}. Now: {}. {} of {of} flagged{reps}.\n", r.status.0, r.status.1, r.flagged());
        for n in &r.notes {
            s += &format!("Note: {n}.\n");
        }
        if let Some(d) = &r.trajectory {
            s += &format!("Both sides replay the base's tape, so the inputs are the same step for step.\n\n{}", d.markdown(trajectory::RUN_LIMIT));
            continue;
        }
        if r.mode == "text" {
            let changed = r.rows.iter().filter(|x| x.flag != compare::Flag::Same).count();
            s += &format!("Compared the printed output: {} numbers, {changed} differ; {} line(s) only in the base, {} only now.\n", r.rows.len(), r.only.0.len(), r.only.1.len());
        }
        let (table, left_out) = compare::table(&r.rows, MAX_ROWS);
        if !table.is_empty() {
            s += "\n";
            s += &table;
        }
        if left_out > 0 && !table.is_empty() {
            s += &format!("\n{left_out} more row(s), unchanged or not key, in ab.json.\n");
        }
        for (what, lines) in [("Only in the base", &r.only.0), ("Only now", &r.only.1)] {
            if !lines.is_empty() {
                s += &format!("\n{what} ({}):\n```\n{}\n```\n", lines.len(), lines.iter().take(12).cloned().collect::<Vec<_>>().join("\n"));
            }
        }
        if !r.shots.is_empty() || !r.shots_lonely.is_empty() {
            let changed: Vec<&ShotDiff> = r.shots.iter().filter(|d| d.error.is_some() || d.changed_pct > 0.0).collect();
            let measured = r.shots.iter().any(|d| d.noise_pct.is_some());
            let beyond = r.shots.iter().filter(|d| d.beyond_noise()).count();
            s += &format!(
                "\nShots: {} compared, {} unchanged ({}), {} changed{} (each image: base | now | heat map).\n",
                r.shots.len(),
                r.shots.iter().filter(|d| d.error.is_none() && d.changed_pct == 0.0).count(),
                if r.spec.kind == Kind::Fixtures { "images identical bit for bit are not listed; past 2 of 255" } else { "no pixel off by more than 8 of 255" },
                changed.len(),
                if measured { format!(", {beyond} beyond the base's own run-to-run change") } else { String::new() },
            );
            if !measured && !changed.is_empty() && r.spec.kind == Kind::Preview {
                s += "The preview runs in real time, so a moving car's shot lands up to a frame apart and its road texture shifts with no change at all (mirror, sparks and cockpit shots: up to 60 % of pixels); `--repeats 2` diffs two base runs to measure that.\n";
            }
            if !changed.is_empty() {
                s += "\n| shot | changed px | base vs base | mean diff | max | image |\n|---|---:|---:|---:|---:|---|\n";
                for d in changed.iter().take(20) {
                    let noise = match d.noise_pct {
                        Some(n) if d.beyond_noise() => format!("{n:.3} % **beyond**"),
                        Some(n) => format!("{n:.3} %"),
                        None => "-".into(),
                    };
                    match &d.error {
                        Some(e) => s += &format!("| {} | - | - | - | - | error: {} |\n", d.name, e.replace('|', "/")),
                        None => s += &format!("| {} | {:.3} % | {noise} | {:.3} | {} | `{}` |\n", d.name, d.changed_pct, d.mean, compare::fmt(d.max), rel(&d.image)),
                    }
                }
            }
            if !r.shots_lonely.is_empty() {
                s += &format!("Unpaired: {}.\n", r.shots_lonely.join(", "));
            }
        }
    }
    s
}

fn run_json(r: &Outcome, rel: &dyn Fn(&Path) -> String) -> Value {
    json!({
        "run": r.spec.name(),
        "command": r.command,
        "mode": r.mode,
        "repeats": r.repeats,
        "base_status": r.status.0,
        "now_status": r.status.1,
        "error": r.error,
        "flagged": r.flagged(),
        "notes": r.notes,
        "seconds": crate::round(r.seconds, 1),
        "logs": r.logs.iter().map(|l| rel(l)).collect::<Vec<_>>(),
        "rows": r.rows.iter().map(Row::json).collect::<Vec<_>>(),
        "only_base": r.only.0,
        "only_now": r.only.1,
        "shots": r.shots.iter().map(|d| json!({
            "name": d.name,
            "changed_pct": d.changed_pct.is_finite().then_some(d.changed_pct),
            "base_vs_base_pct": d.noise_pct,
            "beyond_noise": d.beyond_noise(),
            "mean": d.mean.is_finite().then_some(d.mean),
            "max": d.max.is_finite().then_some(d.max),
            "image": rel(&d.image),
            "error": d.error,
        })).collect::<Vec<_>>(),
        "shots_unpaired": r.shots_lonely,
        "trajectory": r.trajectory.as_ref().map(trajectory::json),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn opts(args: &[&str]) -> Result<Options, String> {
        Options::parse(&args.iter().map(|s| s.to_string()).collect::<Vec<_>>())
    }

    #[test]
    fn the_command_line() {
        let o = opts(&["main"]).unwrap();
        assert_eq!(o.base_ref, "main");
        assert_eq!(o.runs.iter().map(RunSpec::name).collect::<Vec<_>>(), ["lap:3", "preview:10"]);
        assert_eq!(o.profile, "release");
        let o = opts(&["HEAD", "lap:1", "perf", "scenario:spin_recovery", "--repeats", "2", "--profile", "fast-release", "--", "--track", "zandvoort"]).unwrap();
        assert_eq!(o.runs.iter().map(RunSpec::name).collect::<Vec<_>>(), ["lap:1", "perf", "scenario:spin_recovery"]);
        assert_eq!(o.extra, ["--track", "zandvoort"]);
        assert_eq!((o.repeats(&o.runs[0]), o.repeats(&o.runs[1])), (1, 2));
        assert_eq!(opts(&["main", "perf"]).unwrap().repeats(&RunSpec::parse("perf").unwrap()), 3);
        assert!(opts(&[]).is_err());
        assert!(opts(&["main", "lap:0"]).is_err());
        assert!(opts(&["main", "drive"]).is_err());
        assert!(opts(&["main", "lap", "lap:3"]).is_err());
        assert!(opts(&["main", "--profile", "dev"]).is_err());
        assert!(opts(&["--clean"]).unwrap().clean);
        assert!(opts(&["--clean", "main"]).is_err());
        assert_eq!(RunSpec::parse("ffb-replay:parking").unwrap().kind, Kind::Parking);
        assert_eq!(RunSpec::parse("trajectory").unwrap().name(), "trajectory:1");
        assert!(RunSpec::parse("trajectory:0").is_err());
    }

    #[test]
    fn device_commands_are_refused() {
        for bad in [&["main", "--", "menu"][..], &["main", "--", "calibrate-buttons"], &["main", "--", "ffb-spike"], &["main", "--", "drive"]] {
            assert!(opts(bad).is_err(), "{bad:?}");
        }
        assert!(opts(&["main", "--", "--seeds", "3"]).is_ok());
    }

    #[test]
    fn each_run_gets_the_same_arguments_on_both_sides() {
        let dir = Path::new("/x");
        let (b, n) = (Files::of(dir, Side::Base, 1), Files::of(dir, Side::Now, 1));
        let lap = RunSpec::parse("lap").unwrap();
        let extra = vec!["--track".to_string(), "t".to_string()];
        let strip = |a: Vec<String>| a.into_iter().map(|x| x.replace("base-1", "S").replace("now-1", "S")).collect::<Vec<_>>();
        assert_eq!(strip(lap.args(&b, true, &extra)), strip(lap.args(&n, true, &extra)));
        assert_eq!(lap.args(&b, false, &extra), ["lap", "3", "--track", "t"]);
        let bench = RunSpec::parse("bench:4").unwrap();
        assert_eq!(&bench.args(&b, false, &[])[..4], ["bench", "4", "--skies", "june"]);
        assert_eq!(bench.args(&b, false, &["--skies".into(), "all".into()]), ["bench", "4", "--skies", "all"]);
        assert_eq!(RunSpec::parse("perf").unwrap().args(&b, false, &[]), ["preview", "12", "--volume", "0"]);
        let fixtures = RunSpec::parse("fixtures:ff1600_side,zandvoort_tarzan").unwrap();
        let a = fixtures.args(&b, true, &[]);
        assert_eq!((a[0].as_str(), a[1].as_str(), a[2].as_str(), a[4].as_str(), a.len()), ("fixtures", "ff1600_side,zandvoort_tarzan", "--out", "--twice", 5));
        assert_eq!(RunSpec::parse("fixtures").unwrap().name(), "fixtures:all");
        assert!(RunSpec::parse("fixtures:list").is_err() && !Kind::Fixtures.timed() && !Kind::Fixtures.summary());
        assert_eq!(RunSpec::parse("scenario:a,b").unwrap().dir_name(), "scenario-a-b");
        let t = RunSpec::parse("trajectory:2").unwrap();
        assert_eq!(t.args(&b, true, &extra), ["lap".to_string(), "2".into(), "--record".into(), dir.join("inputs.replay").display().to_string(), "--track".into(), "t".into()]);
        assert_eq!(Files::of(dir, Side::Now, 1).trajectory, dir.join("now.traj"));
    }
}
