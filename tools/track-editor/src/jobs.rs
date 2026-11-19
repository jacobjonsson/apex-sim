//! Jobs: `track-import` builds (a preview into `out/`, or applied into
//! `data/`) and `drive lap` runs on a build, as subprocesses from the
//! repository's root, their output kept line by line and sent as events.
//! One job at a time per track.
//!
//! The tools are the sibling executables next to this one when they are
//! there (`cargo build --profile fast-release -p apex-track-import -p
//! apex-drive` puts them beside `track-editor`; `drive` also from the
//! target folder's `release` or `fast-release`, the newest), else `cargo
//! run --profile fast-release -p <package> --`. Only `drive lap` is ever
//! run: no mode that drives a wheel (CLAUDE.md).

use crate::events::Hub;
use crate::util::now_iso;
use serde::Serialize;
use serde_json::{Value, json};
use std::io::{BufRead, BufReader, Read};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

/// A tool a job runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tool {
    TrackImport,
    Drive,
}

impl Tool {
    fn exe(self) -> &'static str {
        match self {
            Self::TrackImport => "track-import",
            Self::Drive => "drive",
        }
    }

    fn package(self) -> &'static str {
        match self {
            Self::TrackImport => "apex-track-import",
            Self::Drive => "apex-drive",
        }
    }
}

/// The program and its leading arguments for a tool: the sibling
/// executable in `exe_dir` if there is one (for `drive`, the newest of
/// that and the target folder's `release` and `fast-release` builds:
/// robot laps need not wait for a build), else `cargo run --profile
/// fast-release` (see [`build_command`]).
pub fn program(tool: Tool, exe_dir: Option<&Path>) -> (PathBuf, Vec<String>) {
    if let Some(p) = find_exe(tool, exe_dir) {
        return (p, Vec::new());
    }
    (PathBuf::from("cargo"), ["run", "--profile", "fast-release", "-p", tool.package(), "--"].iter().map(|s| s.to_string()).collect())
}

/// A tool's executable: beside this one (`exe_dir`); for `drive` also in
/// the target folder's (`exe_dir`'s parent, or `CARGO_TARGET_DIR`)
/// `release` and `fast-release`, the newest of them.
pub fn find_exe(tool: Tool, exe_dir: Option<&Path>) -> Option<PathBuf> {
    let name = format!("{}{}", tool.exe(), std::env::consts::EXE_SUFFIX);
    let mut dirs: Vec<PathBuf> = exe_dir.map(Path::to_path_buf).into_iter().collect();
    if tool == Tool::Drive {
        let targets = exe_dir.and_then(Path::parent).map(Path::to_path_buf).into_iter().chain(std::env::var_os("CARGO_TARGET_DIR").map(PathBuf::from));
        for t in targets {
            dirs.extend(["release", "fast-release"].map(|p| t.join(p)));
        }
    }
    let mtime = |p: &Path| std::fs::metadata(p).and_then(|m| m.modified()).ok();
    dirs.iter().map(|d| d.join(&name)).filter(|p| p.is_file()).max_by_key(|p| mtime(p))
}

/// The command that builds a tool once (`cargo build --profile
/// fast-release -p <package>`), for when [`find_exe`] finds none.
pub fn build_command(tool: Tool) -> Vec<String> {
    ["build", "--profile", "fast-release", "-p", tool.package()].iter().map(|s| s.to_string()).collect()
}

/// Where a build goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Target {
    /// Into the preview folder (`--out`); `data/` is left alone.
    Preview,
    /// Into `data/`, as the sim loads it.
    Apply,
}

impl Target {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s {
            "preview" => Ok(Self::Preview),
            "apply" => Ok(Self::Apply),
            other => Err(format!("target {other:?} is preview or apply")),
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Preview => "preview",
            Self::Apply => "apply",
        }
    }
}

/// `track-import`'s arguments: the recipe (relative to the root), the
/// preview folder for a preview, the summary file, `--no-edits`.
pub fn build_args(recipe: &str, target: Target, preview_dir: &Path, summary: &Path, edits: bool) -> Vec<String> {
    let mut a = vec![recipe.to_string()];
    if target == Target::Preview {
        a.extend(["--out".to_string(), preview_dir.to_string_lossy().into_owned()]);
    }
    a.extend(["--summary".to_string(), summary.to_string_lossy().into_owned()]);
    if !edits {
        a.push("--no-edits".into());
    }
    a
}

/// `drive lap`'s arguments: the laps, the track (`--track` takes an id or
/// a file relative to `data/`; an absolute path works as one), the summary,
/// and where the robot's replay goes (`--record`; [`JOB`] in it becomes
/// the job's own name, so laps never overwrite each other's replay).
pub fn lap_args(laps: u32, track: &str, summary: &Path, replay: &Path) -> Vec<String> {
    vec![
        "lap".into(),
        laps.to_string(),
        "--track".into(),
        track.into(),
        "--summary".into(),
        summary.to_string_lossy().into_owned(),
        "--record".into(),
        replay.to_string_lossy().into_owned(),
    ]
}

/// In a job's arguments: replaced by its start time and id
/// (`20261118T210405-j3`) when it starts.
pub const JOB: &str = "{job}";

/// Most laps a job drives.
pub const MAX_LAPS: u32 = 10;

/// What a job runs.
#[derive(Debug, Clone)]
pub struct Spec {
    pub kind: Kind,
    pub track: String,
    /// The build target (builds) or the build driven (laps).
    pub target: String,
    pub program: PathBuf,
    pub args: Vec<String>,
    pub cwd: PathBuf,
    /// The JSON summary the tool writes.
    pub summary: PathBuf,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    Build,
    Lap,
    /// `track-import fetch RECIPE` (the import wizard's): its download
    /// prompt is answered "y" on stdin, as the caller confirmed.
    Fetch,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    Running,
    Ok,
    Failed,
}

/// A job as the API shows it.
#[derive(Debug, Clone, Serialize)]
pub struct Job {
    pub id: String,
    pub kind: Kind,
    pub track: String,
    pub target: String,
    pub status: Status,
    pub started: String,
    pub finished: Option<String>,
    /// The command line, for rerunning by hand.
    pub command: String,
    pub log: Vec<String>,
    /// Builds: the summary JSON; laps: the lap times and offs (see
    /// [`parse_lap`]) with drive's summary.
    pub result: Value,
    pub error: Option<String>,
}

impl Job {
    /// Without the log (for lists): its line count instead.
    pub fn brief(&self) -> Value {
        let mut v = serde_json::to_value(self).unwrap_or_default();
        v["log"] = Value::Null;
        v["log_lines"] = json!(self.log.len());
        v
    }
}

/// The jobs since the server started.
#[derive(Debug, Default)]
pub struct Jobs {
    list: Mutex<Vec<Job>>,
    done: Condvar,
}

impl Jobs {
    fn lock(&self) -> std::sync::MutexGuard<'_, Vec<Job>> {
        self.list.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    pub fn get(&self, id: &str) -> Option<Job> {
        self.lock().iter().find(|j| j.id == id).cloned()
    }

    /// The jobs, newest first (of one track, if given).
    pub fn list(&self, track: Option<&str>) -> Vec<Job> {
        self.lock().iter().rev().filter(|j| track.is_none_or(|t| j.track == t)).cloned().collect()
    }

    /// Start a job; Err (409) if one is running on the track.
    pub fn start(self: &Arc<Self>, mut spec: Spec, hub: &Arc<Hub>) -> Result<Job, String> {
        let job = {
            let mut list = self.lock();
            if let Some(j) = list.iter().find(|j| j.track == spec.track && j.status == Status::Running) {
                return Err(format!("job {} is running on {}", j.id, spec.track));
            }
            let id = format!("j{}", list.len() + 1);
            let started = now_iso();
            let tag = format!("{}-{id}", started.replace(['-', ':', 'Z'], ""));
            spec.args.iter_mut().for_each(|a| *a = a.replace(JOB, &tag));
            let job = Job {
                id,
                kind: spec.kind,
                track: spec.track.clone(),
                target: spec.target.clone(),
                status: Status::Running,
                started,
                finished: None,
                command: std::iter::once(spec.program.to_string_lossy().into_owned()).chain(spec.args.iter().cloned()).collect::<Vec<_>>().join(" "),
                log: Vec::new(),
                result: Value::Null,
                error: None,
            };
            list.push(job.clone());
            job
        };
        hub.send(&json!({ "type": "job", "job": event(&job, &[]) }));
        let (jobs, hub, id) = (Arc::clone(self), Arc::clone(hub), job.id.clone());
        std::thread::spawn(move || jobs.run(&id, &spec, &hub));
        Ok(job)
    }

    /// Wait for a job to finish, at most `timeout` (None: until it does);
    /// the job as it then is.
    pub fn wait(&self, id: &str, timeout: Option<Duration>) -> Option<Job> {
        let until = timeout.map(|t| std::time::Instant::now() + t);
        let mut list = self.lock();
        loop {
            let j = list.iter().find(|j| j.id == id)?;
            let left = until.map(|u| u.saturating_duration_since(std::time::Instant::now()));
            if j.status != Status::Running || left == Some(Duration::ZERO) {
                return Some(j.clone());
            }
            list = match left {
                Some(d) => self.done.wait_timeout(list, d).map(|(g, _)| g).unwrap_or_else(|e| e.into_inner().0),
                None => self.done.wait(list).unwrap_or_else(std::sync::PoisonError::into_inner),
            };
        }
    }

    fn with<T>(&self, id: &str, f: impl FnOnce(&mut Job) -> T) -> Option<T> {
        self.lock().iter_mut().find(|j| j.id == id).map(f)
    }

    fn run(&self, id: &str, spec: &Spec, hub: &Hub) {
        let lines: Arc<Mutex<Vec<String>>> = Arc::default();
        let mut cmd = Command::new(&spec.program);
        let answer = (spec.kind == Kind::Fetch).then_some("y\n");
        cmd.args(&spec.args).current_dir(&spec.cwd).stdin(if answer.is_some() { Stdio::piped() } else { Stdio::null() }).stdout(Stdio::piped()).stderr(Stdio::piped());
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            // CREATE_NO_WINDOW: no console flashing up for a child.
            cmd.creation_flags(0x0800_0000);
        }
        let _ = std::fs::remove_file(&spec.summary);
        let (status, error) = match cmd.spawn() {
            Err(e) => (Status::Failed, Some(format!("{}: {e}", spec.program.display()))),
            Ok(mut child) => {
                if let (Some(a), Some(mut stdin)) = (answer, child.stdin.take()) {
                    use std::io::Write as _;
                    let _ = stdin.write_all(a.as_bytes());
                }
                let readers: Vec<_> = [child.stdout.take().map(|o| Box::new(o) as Box<dyn Read + Send>), child.stderr.take().map(|e| Box::new(e) as Box<dyn Read + Send>)]
                    .into_iter()
                    .flatten()
                    .map(|r| {
                        let lines = Arc::clone(&lines);
                        std::thread::spawn(move || {
                            for line in BufReader::new(r).lines().map_while(Result::ok) {
                                lines.lock().unwrap_or_else(std::sync::PoisonError::into_inner).push(line.trim_end().to_string());
                            }
                        })
                    })
                    .collect();
                let mut sent = 0;
                let exit = loop {
                    std::thread::sleep(Duration::from_millis(200));
                    sent = self.pass_on(id, &lines, sent, hub);
                    match child.try_wait() {
                        Ok(Some(s)) => break Ok(s),
                        Ok(None) => {}
                        Err(e) => break Err(e),
                    }
                };
                for r in readers {
                    let _ = r.join();
                }
                self.pass_on(id, &lines, sent, hub);
                match exit {
                    Ok(s) if s.success() => (Status::Ok, None),
                    Ok(s) => (Status::Failed, Some(format!("exit status {}", s.code().map_or("?".into(), |c| c.to_string())))),
                    Err(e) => (Status::Failed, Some(e.to_string())),
                }
            }
        };
        let summary = std::fs::read_to_string(&spec.summary).ok().and_then(|t| serde_json::from_str::<Value>(&t).ok());
        let log = self.get(id).map(|j| j.log).unwrap_or_default();
        let result = match spec.kind {
            Kind::Build | Kind::Fetch => summary.clone().unwrap_or(Value::Null),
            Kind::Lap => {
                let mut r = parse_lap(&log, summary.clone());
                r["replay"] = json!(spec.args.iter().skip_while(|a| *a != "--record").nth(1));
                r
            }
        };
        // A summary that says it failed fails the job, whatever the exit,
        // and says why better than an exit status does.
        let (status, error) = match (&summary, status) {
            (Some(s), _) if s.get("ok") == Some(&Value::Bool(false)) => {
                (Status::Failed, Some(s.get("error").and_then(Value::as_str).unwrap_or("the summary says it failed").to_string()))
            }
            _ => (status, error),
        };
        // The event first, then the job's state: whoever waits on the job
        // sees it finished after its event went out.
        let Some(mut j) = self.get(id) else { return };
        j.status = status;
        j.error = error;
        j.result = result;
        j.finished = Some(now_iso());
        let mut e = event(&j, &[]);
        e["result"] = j.result.clone();
        e["error"] = json!(j.error);
        hub.send(&json!({ "type": "job", "job": e }));
        self.with(id, |slot| *slot = j);
        self.done.notify_all();
    }

    /// Move new output lines into the job's log and send them; returns how
    /// many have been passed on.
    fn pass_on(&self, id: &str, lines: &Mutex<Vec<String>>, sent: usize, hub: &Hub) -> usize {
        let new: Vec<String> = lines.lock().unwrap_or_else(std::sync::PoisonError::into_inner)[sent..].to_vec();
        if new.is_empty() {
            return sent;
        }
        let job = self.with(id, |j| {
            j.log.extend(new.iter().cloned());
            j.clone()
        });
        if let Some(j) = job {
            hub.send(&json!({ "type": "job", "job": event(&j, &new) }));
        }
        sent + new.len()
    }
}

/// A job's event: its state and the lines new since the last.
fn event(j: &Job, lines: &[String]) -> Value {
    json!({ "id": j.id, "kind": j.kind, "track": j.track, "target": j.target, "status": j.status, "started": j.started, "finished": j.finished, "lines": lines })
}

/// `m:ss.sss` [s].
fn lap_time(t: &str) -> Option<f64> {
    let (m, s) = t.split_once(':')?;
    Some(m.parse::<f64>().ok()? * 60.0 + s.parse::<f64>().ok()?)
}

/// What `drive lap` printed: each lap's time (`  lap 2: 1:38.214 ...`),
/// where it left the track (`  track limits at s = 812 m: lap 2 invalid`),
/// the valid count (`2/3 laps valid; ...`), the marshal's rescues; and
/// drive's own summary JSON when it wrote one.
pub fn parse_lap(log: &[String], summary: Option<Value>) -> Value {
    let mut laps = Vec::new();
    let mut offs = Vec::new();
    let (mut valid, mut rescues) = (None, 0u64);
    for l in log {
        let t = l.trim_start();
        if let Some(rest) = t.strip_prefix("lap ")
            && let Some((n, after)) = rest.split_once(": ")
            && let Ok(n) = n.parse::<u32>()
            && let Some(time) = after.split_whitespace().next()
            && let Some(secs) = lap_time(time)
        {
            laps.push(json!({ "lap": n, "time": time, "seconds": secs }));
        } else if let Some(rest) = t.strip_prefix("track limits at s = ")
            && let Some((s, after)) = rest.split_once(" m: lap ")
        {
            offs.push(json!({ "s": s.parse::<f64>().ok(), "lap": after.split_whitespace().next().and_then(|n| n.parse::<u32>().ok()) }));
        } else if let Some((v, _)) = t.split_once(" laps valid")
            && v.contains('/')
        {
            valid = Some(v.to_string());
        } else if let Some(rest) = t.strip_prefix("the marshal put the robot back on the track ") {
            rescues = rest.split_whitespace().next().and_then(|n| n.parse().ok()).unwrap_or(0);
        }
    }
    let best = laps.iter().filter_map(|l| l["seconds"].as_f64()).fold(None, |b: Option<f64>, t| Some(b.map_or(t, |b| b.min(t))));
    json!({ "laps": laps, "best": best, "offs": offs, "valid": valid, "marshal_rescues": rescues, "summary": summary })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The command lines: a preview goes to its folder, an apply does not
    /// say where (data/); laps name the track and summary.
    #[test]
    fn arguments() {
        let a = build_args("data/tracks/import/zandvoort.toml", Target::Preview, Path::new("out/p"), Path::new("out/s.json"), true);
        assert_eq!(a, ["data/tracks/import/zandvoort.toml", "--out", "out/p", "--summary", "out/s.json"]);
        let b = build_args("r.toml", Target::Apply, Path::new("out/p"), Path::new("s.json"), false);
        assert_eq!(b, ["r.toml", "--summary", "s.json", "--no-edits"]);
        assert_eq!(
            lap_args(2, "tracks/zandvoort.toml", Path::new("l.json"), Path::new("lap-{job}.replay")),
            ["lap", "2", "--track", "tracks/zandvoort.toml", "--summary", "l.json", "--record", "lap-{job}.replay"]
        );
        let dir = std::env::temp_dir().join(format!("track-editor-prog-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        assert_eq!(program(Tool::TrackImport, Some(&dir)).0, PathBuf::from("cargo"));
        assert_eq!(program(Tool::TrackImport, None).1, ["run", "--profile", "fast-release", "-p", "apex-track-import", "--"]);
        let exe = dir.join(format!("track-import{}", std::env::consts::EXE_SUFFIX));
        std::fs::write(&exe, b"").unwrap();
        assert_eq!(program(Tool::TrackImport, Some(&dir)), (exe, vec![]));
        assert_eq!(build_command(Tool::Drive), ["build", "--profile", "fast-release", "-p", "apex-drive"]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// `drive` comes from beside the editor or from the target folder's
    /// release or fast-release build, the newest.
    #[test]
    fn drive_is_found_in_either_profile() {
        let target = std::env::temp_dir().join(format!("track-editor-target-{}", std::process::id()));
        let editor = target.join("debug");
        let (rel, fast) = (target.join("release"), target.join("fast-release"));
        for d in [&editor, &rel, &fast] {
            std::fs::create_dir_all(d).unwrap();
        }
        let exe = |d: &Path| d.join(format!("drive{}", std::env::consts::EXE_SUFFIX));
        if std::env::var_os("CARGO_TARGET_DIR").is_none() {
            assert_eq!(find_exe(Tool::Drive, Some(&editor)), None);
        }
        std::fs::write(exe(&rel), b"old").unwrap();
        assert_eq!(find_exe(Tool::Drive, Some(&editor)), Some(exe(&rel)));
        std::thread::sleep(Duration::from_millis(30));
        std::fs::write(exe(&fast), b"new").unwrap();
        assert_eq!(program(Tool::Drive, Some(&editor)), (exe(&fast), vec![]));
        // track-import only from beside the editor (a stale one elsewhere
        // would build without the edits' newest rules).
        std::fs::write(rel.join(format!("track-import{}", std::env::consts::EXE_SUFFIX)), b"").unwrap();
        assert_eq!(find_exe(Tool::TrackImport, Some(&editor)), None);
        let _ = std::fs::remove_dir_all(&target);
    }

    /// A fetch job answers the tool's question with "y" on stdin (the
    /// wizard's caller confirmed); other jobs get no stdin.
    #[test]
    fn a_fetch_job_answers_yes() {
        let dir = std::env::temp_dir().join(format!("track-editor-fetch-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let (program, args): (PathBuf, Vec<String>) = if cfg!(windows) {
            let bat = dir.join("ask.bat");
            std::fs::write(&bat, "@echo off\r\nset /p A=Download? [y/N] \r\necho.\r\necho got %A%\r\n").unwrap();
            (bat, vec![])
        } else {
            let sh = dir.join("ask.sh");
            std::fs::write(&sh, "printf 'Download? [y/N] '\nread a\necho\necho got $a\n").unwrap();
            ("sh".into(), vec![sh.to_string_lossy().into_owned()])
        };
        let jobs = Arc::new(Jobs::default());
        let hub = Arc::new(Hub::default());
        let spec = Spec { kind: Kind::Fetch, track: "new".into(), target: "fetch".into(), program, args, cwd: dir.clone(), summary: dir.join("none.json") };
        let j = jobs.start(spec, &hub).unwrap();
        let done = jobs.wait(&j.id, Some(Duration::from_secs(30))).unwrap();
        assert_eq!(done.status, Status::Ok, "{done:?}");
        assert!(done.log.iter().any(|l| l == "got y"), "{:?}", done.log);
        assert_eq!(done.result, Value::Null);
        assert_eq!(serde_json::to_value(done.kind).unwrap(), "fetch");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn lap_output_is_parsed() {
        let log: Vec<String> = [
            "robot driving 2 timed laps of Circuit Zandvoort (4259 m), ...",
            "  track limits at s = 812 m: lap 1 invalid",
            "  lap 1: 1:41.250  tires ...",
            "         sectors 31.2 / ...",
            "  lap 2: 1:38.214  tires ...",
            "1/2 laps valid; best sectors 30.1 / 35.2 / 33.0, ideal lap 1:38.300; ...",
            "the marshal put the robot back on the track 1 times",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        let r = parse_lap(&log, None);
        assert_eq!(r["laps"].as_array().unwrap().len(), 2);
        assert_eq!(r["laps"][1]["time"], "1:38.214");
        assert!((r["best"].as_f64().unwrap() - 98.214).abs() < 1e-9);
        assert_eq!(r["offs"][0]["s"], 812.0);
        assert_eq!(r["offs"][0]["lap"], 1);
        assert_eq!(r["valid"], "1/2");
        assert_eq!(r["marshal_rescues"], 1);
    }

    /// A job runs a program, keeps its output, sends it as events, and
    /// a second job on the same track waits its turn (409).
    #[test]
    fn runs_a_job() {
        let dir = std::env::temp_dir().join(format!("track-editor-job-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let summary = dir.join("s.json");
        // A stand-in tool: prints two lines (one to stderr) and writes a summary.
        let (program, args): (PathBuf, Vec<String>) = if cfg!(windows) {
            let bat = dir.join("tool.bat");
            std::fs::write(&bat, "@echo off\r\necho one\r\necho two 1>&2\r\necho {\"ok\":true,\"length\":4259.6}> s.json\r\n").unwrap();
            (bat, vec![])
        } else {
            let sh = dir.join("tool.sh");
            std::fs::write(&sh, "echo one\necho two 1>&2\necho '{\"ok\":true,\"length\":4259.6}' > s.json\n").unwrap();
            ("sh".into(), vec![sh.to_string_lossy().into_owned()])
        };
        let jobs = Arc::new(Jobs::default());
        let hub = Arc::new(Hub::default());
        let rx = hub.subscribe();
        let spec = Spec { kind: Kind::Build, track: "z".into(), target: "preview".into(), program, args, cwd: dir.clone(), summary };
        let j = jobs.start(spec.clone(), &hub).unwrap();
        // While it runs (or just after), a second on z is refused unless it finished.
        if let Err(e) = jobs.start(spec, &hub) {
            assert!(e.contains("running"));
        }
        let done = jobs.wait(&j.id, None).unwrap();
        assert_eq!(done.status, Status::Ok, "{done:?}");
        let mut log = done.log.clone();
        log.sort();
        assert_eq!(log, ["one", "two"]);
        assert_eq!(done.result["length"], 4259.6);
        let events: Vec<String> = rx.try_iter().collect();
        assert!(events.iter().any(|e| e.contains("\"status\":\"ok\"")), "{events:?}");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
