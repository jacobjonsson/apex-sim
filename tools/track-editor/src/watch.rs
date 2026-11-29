use crate::cli::Args;
use crate::notes::{Message, Note, Notes};
use crate::util::{mtime_ms, now_iso};
use crate::workspace::{Build, TrackInfo, Workspace};
use serde_json::Value;
use std::collections::{BTreeMap, HashSet};
use std::fs::File;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

pub const NO_APPLY: &str = "APEX_TRACK_EDITOR_NO_APPLY";
pub const BUDGET_USD: f64 = 5.0;
pub const TIMEOUT_MIN: f64 = 30.0;
pub const POLL_S: f64 = 5.0;
const STALE_LOCK: Duration = Duration::from_secs(12 * 3600);

pub const DEFAULT_COMMAND: [&str; 14] = [
    "claude",
    "-p",
    "{prompt}",
    "--max-budget-usd",
    "{budget}",
    "--output-format",
    "json",
    "--allowedTools",
    "Read",
    "Glob",
    "Grep",
    "Edit(data/tracks/edits/**)",
    "Bash(cargo run --profile fast-release -p apex-track-editor --:*)",
    "Bash(target/fast-release/track-editor:*)",
];

pub const PROMPT: &str = "You were started by `track-editor watch {track}` to work note {note} on the track {track}, alone and without a person to ask. \
Follow the track-editor skill (.claude/skills/track-editor/SKILL.md) for this one note: read it (`cargo run --profile fast-release -p apex-track-editor -- notes {track}`), \
look at the place, fix it in data/tracks/edits/ (edit only that file), preview the fix (`... preview {track}`) and run robot laps on the preview when the asphalt moved, \
then answer with `... note {track} reply {note} \"what you did, the numbers before -> after\" --edits IDS`. \
Never apply to data/ (no build --apply: it is refused here) and never resolve the note. If the note needs Jacob, or you cannot fix it, reply saying so and why instead of guessing. \
The watcher posts the trail (time, edits, findings, laps, pictures) after you. The note: {text}";

pub fn apply_forbidden() -> bool {
    std::env::var_os(NO_APPLY).is_some_and(|v| !v.is_empty() && v != "0")
}

#[derive(Debug, Clone, PartialEq)]
pub struct Config {
    pub command: Vec<String>,
    pub budget: f64,
    pub timeout: Duration,
    pub poll: Duration,
    pub all: bool,
    pub once: bool,
    pub dry_run: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            command: DEFAULT_COMMAND.iter().map(|s| s.to_string()).collect(),
            budget: BUDGET_USD,
            timeout: Duration::from_secs_f64(TIMEOUT_MIN * 60.0),
            poll: Duration::from_secs_f64(POLL_S),
            all: false,
            once: false,
            dry_run: false,
        }
    }
}

impl Config {
    pub fn parse(a: &Args) -> Result<Self, String> {
        a.only(&["--command", "--budget", "--timeout", "--poll", "--all", "--once", "--dry-run"])?;
        let mut c = Self::default();
        if let Some(cmd) = a.get("--command") {
            c.command = cmd.split_whitespace().map(str::to_string).collect();
            if c.command.is_empty() {
                return Err("--command: a program and its arguments".into());
            }
        }
        if let Some(b) = a.num("--budget")? {
            if !(0.01..=100.0).contains(&b) {
                return Err("--budget: 0.01 .. 100 USD a note".into());
            }
            c.budget = b;
        }
        if let Some(m) = a.num("--timeout")? {
            if !(0.01..=600.0).contains(&m) {
                return Err("--timeout: 0.01 .. 600 minutes".into());
            }
            c.timeout = Duration::from_secs_f64(m * 60.0);
        }
        if let Some(s) = a.num("--poll")? {
            if !(0.1..=3600.0).contains(&s) {
                return Err("--poll: 0.1 .. 3600 s".into());
            }
            c.poll = Duration::from_secs_f64(s);
        }
        c.all = a.has("--all");
        c.once = a.has("--once");
        c.dry_run = a.has("--dry-run");
        Ok(c)
    }
}

pub fn key(n: &Note) -> (String, usize) {
    (n.id.clone(), n.thread.len())
}

pub fn next<'a>(notes: &'a Notes, skip: &HashSet<(String, usize)>) -> Option<&'a Note> {
    notes.waiting().filter(|n| !skip.contains(&key(n))).min_by(|a, b| last_time(a).cmp(last_time(b)))
}

fn last_time(n: &Note) -> &str {
    n.thread.last().map_or(n.created.as_str(), |m| m.time.as_str())
}

pub fn one_line(s: &str) -> String {
    s.split_whitespace().collect::<Vec<_>>().join(" ")
}

pub fn expand(command: &[String], vars: &BTreeMap<&str, String>) -> Vec<String> {
    command
        .iter()
        .map(|arg| {
            let mut out = arg.clone();
            for (k, v) in vars {
                out = out.replace(&format!("{{{k}}}"), v);
            }
            out
        })
        .collect()
}

pub fn variables(track: &str, n: &Note, budget: f64, log_dir: &str) -> BTreeMap<&'static str, String> {
    let text = n.thread.iter().map(|m| format!("{}: {}", m.author, m.text)).collect::<Vec<_>>().join(" / ");
    let mut v = BTreeMap::from([("track", track.to_string()), ("note", n.id.clone()), ("budget", format!("{budget:.2}")), ("log_dir", log_dir.to_string()), ("text", one_line(&text))]);
    let prompt = PROMPT.replace("{track}", track).replace("{note}", &n.id).replace("{text}", &v["text"]);
    v.insert("prompt", prompt);
    v
}

pub fn edit_ids(text: &str) -> BTreeMap<String, String> {
    let Ok(e) = apex_track_import::edits::Edits::parse(text) else { return BTreeMap::new() };
    let Ok(Value::Object(v)) = serde_json::to_value(&e) else { return BTreeMap::new() };
    v.values()
        .filter_map(Value::as_array)
        .flatten()
        .filter_map(|x| Some((x.get("id")?.as_str()?.to_string(), x.to_string())))
        .collect()
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Change {
    pub id: String,
    pub what: &'static str,
}

pub fn edits_changed(before: &str, after: &str) -> Vec<Change> {
    let (a, b) = (edit_ids(before), edit_ids(after));
    let mut out: Vec<Change> = b
        .iter()
        .filter_map(|(id, v)| match a.get(id) {
            None => Some(Change { id: id.clone(), what: "new" }),
            Some(old) if old != v => Some(Change { id: id.clone(), what: "changed" }),
            Some(_) => None,
        })
        .collect();
    out.extend(a.keys().filter(|id| !b.contains_key(*id)).map(|id| Change { id: id.clone(), what: "removed" }));
    out
}

#[derive(Debug)]
pub struct Lock {
    path: PathBuf,
}

impl Lock {
    pub fn take(path: &Path) -> Result<Self, String> {
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        }
        let stale = std::fs::metadata(path).and_then(|m| m.modified()).ok().and_then(|t| t.elapsed().ok()).is_some_and(|age| age > STALE_LOCK);
        if stale {
            let _ = std::fs::remove_file(path);
        }
        match std::fs::OpenOptions::new().write(true).create_new(true).open(path) {
            Ok(mut f) => {
                use std::io::Write as _;
                let _ = writeln!(f, "pid {} since {}", std::process::id(), now_iso());
                Ok(Self { path: path.to_path_buf() })
            }
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => Err(format!(
                "another track-editor watch works this track ({}: {}); one at a time per track. Remove the file if none runs.",
                path.display(),
                std::fs::read_to_string(path).unwrap_or_default().trim()
            )),
            Err(e) => Err(format!("{}: {e}", path.display())),
        }
    }
}

impl Drop for Lock {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Outcome {
    pub code: Option<i32>,
    pub timed_out: bool,
    pub elapsed: Duration,
    pub log: String,
}

pub fn resolve_program(name: &str) -> PathBuf {
    let p = Path::new(name);
    if !cfg!(windows) || p.extension().is_some() || p.components().count() > 1 {
        return p.to_path_buf();
    }
    std::env::var_os("PATH")
        .iter()
        .flat_map(std::env::split_paths)
        .flat_map(|dir| ["exe", "cmd", "bat"].map(|ext| dir.join(format!("{name}.{ext}"))))
        .find(|c| c.is_file())
        .unwrap_or_else(|| p.to_path_buf())
}

pub fn run_agent(args: &[String], cwd: &Path, log: &Path, timeout: Duration) -> Result<Outcome, String> {
    let (program, rest) = args.split_first().ok_or("an empty command")?;
    let out = File::create(log).map_err(|e| format!("{}: {e}", log.display()))?;
    let err = out.try_clone().map_err(|e| format!("{}: {e}", log.display()))?;
    let started = Instant::now();
    let mut child = Command::new(resolve_program(program))
        .args(rest)
        .current_dir(cwd)
        .env(NO_APPLY, "1")
        .stdin(Stdio::null())
        .stdout(Stdio::from(out))
        .stderr(Stdio::from(err))
        .spawn()
        .map_err(|e| format!("{program}: {e}"))?;
    let (code, timed_out) = loop {
        if let Some(st) = child.try_wait().map_err(|e| format!("{program}: {e}"))? {
            break (st.code(), false);
        }
        if started.elapsed() > timeout {
            let _ = child.kill();
            let _ = child.wait();
            break (None, true);
        }
        std::thread::sleep(Duration::from_millis(100));
    };
    Ok(Outcome { code, timed_out, elapsed: started.elapsed(), log: std::fs::read_to_string(log).unwrap_or_default() })
}

pub fn agent_result(log: &str) -> Option<Value> {
    log.lines().rev().filter(|l| l.trim_start().starts_with('{')).find_map(|l| serde_json::from_str::<Value>(l.trim()).ok().filter(|v| v.get("type").is_some() || v.get("num_turns").is_some()))
}

#[derive(Debug, Clone, PartialEq)]
struct Snapshot {
    edits: String,
    preview: Option<u64>,
    lap_preview: Option<u64>,
    data: Vec<Option<u64>>,
}

impl Snapshot {
    fn take(ws: &Workspace, t: &TrackInfo) -> Self {
        let dir = ws.editor_dir(&t.id);
        Self {
            edits: ws.edits_path(t).and_then(|p| std::fs::read_to_string(p).ok()).unwrap_or_default(),
            preview: mtime_ms(&dir.join("preview-summary.json")),
            lap_preview: mtime_ms(&dir.join("lap-preview-summary.json")),
            data: crate::events::build_files(ws, t, Build::Current).iter().map(|p| mtime_ms(p)).collect(),
        }
    }
}

fn minutes(d: Duration) -> String {
    let s = d.as_secs();
    if s >= 60 { format!("{} min {} s", s / 60, s % 60) } else { format!("{:.1} s", d.as_secs_f64()) }
}

fn findings_text(ws: &Workspace, t: &TrackInfo, build: Build) -> Option<String> {
    let v = crate::findings::findings(ws, t, build).ok()?;
    let list = v["findings"].as_array()?;
    let count = |sev: &str| list.iter().filter(|f| f["severity"] == sev).count();
    Some(format!("{} (fail {}, warn {})", list.len(), count("fail"), count("warn")))
}

fn lap_text(ws: &Workspace, t: &TrackInfo, build: Build) -> Option<String> {
    let l = crate::recorded::robot_lap(ws, &t.id, build)?;
    let m = (l.time / 60.0).floor();
    Some(format!("{m:.0}:{:06.3}{}", l.time - 60.0 * m, if l.valid { "" } else { " (invalid)" }))
}

fn copy_pictures(ws: &Workspace, t: &TrackInfo, changed: &[Change], run_dir: &Path) -> Vec<String> {
    let edits = ws.preview_dir(&t.id).join("edits");
    let names = std::iter::once("all".to_string()).chain(changed.iter().filter(|c| c.what != "removed").map(|c| c.id.clone()));
    names
        .filter_map(|n| {
            let from = edits.join(format!("{n}.png"));
            let to = run_dir.join(format!("{n}.png"));
            std::fs::copy(&from, &to).ok().map(|_| ws.rel(&to))
        })
        .collect()
}

pub fn trail(o: &Outcome, replied: bool, changed: &[Change], extra: &[String], log: &str, budget: f64) -> String {
    let mut parts = Vec::new();
    let how = if o.timed_out {
        format!("was stopped after {} (the time limit)", minutes(o.elapsed))
    } else {
        format!("ran {} (exit {})", minutes(o.elapsed), o.code.map_or("none".into(), |c| c.to_string()))
    };
    let usage = agent_result(&o.log).map(|r| {
        let turns = r["num_turns"].as_u64().map(|n| format!("{n} turns"));
        let cost = r["total_cost_usd"].as_f64().map(|c| format!("${c:.2} of at most ${budget:.2}"));
        [turns, cost].into_iter().flatten().collect::<Vec<_>>().join(", ")
    });
    parts.push(format!("Watcher: the agent {how}{}.", usage.filter(|u| !u.is_empty()).map_or(String::new(), |u| format!("; {u}"))));
    parts.push(if replied { "It replied above.".into() } else { "It did not reply: read its log; the note stays open and is not taken again until someone answers it.".into() });
    if changed.is_empty() {
        parts.push("No edits changed.".into());
    } else {
        parts.push(format!("Edits: {}.", changed.iter().map(|c| format!("{} {}", c.id, c.what)).collect::<Vec<_>>().join(", ")));
    }
    parts.extend(extra.iter().cloned());
    parts.push(format!("Log: {log}"));
    parts.join(" ")
}

pub fn work(ws: &Workspace, t: &TrackInfo, cfg: &Config, path: &Path, n: &Note) -> Result<String, String> {
    let stamp = now_iso();
    let run_dir = ws.editor_dir(&t.id).join("watch").join(format!("{}-{}", n.id, stamp.replace([':', '-'], "")));
    std::fs::create_dir_all(&run_dir).map_err(|e| format!("{}: {e}", run_dir.display()))?;
    let log = run_dir.join("agent.log");
    let vars = variables(&t.id, n, cfg.budget, &ws.rel(&run_dir));
    let args = expand(&cfg.command, &vars);
    let before = Snapshot::take(ws, t);
    let shown = args.iter().map(|a| if a.len() > 60 { format!("\"{}...\"", a.chars().take(40).collect::<String>()) } else { a.clone() }).collect::<Vec<_>>().join(" ");
    let pick = format!(
        "Picked up by track-editor watch at {stamp}: running `{shown}` (at most ${:.2}, {}). Log: {}",
        cfg.budget,
        minutes(cfg.timeout),
        ws.rel(&log)
    );
    post(path, &n.id, &pick, Vec::new(), Vec::new())?;
    let start_len = n.thread.len() + 1;
    let outcome = match run_agent(&args, &ws.root(), &log, cfg.timeout) {
        Ok(o) => o,
        Err(e) => {
            let text = format!("Watcher: could not start the agent: {e}. Is it installed and on PATH? (track-editor watch --command sets it.)");
            post(path, &n.id, &text, Vec::new(), Vec::new())?;
            return Err(e);
        }
    };
    let after = Snapshot::take(ws, t);
    let notes = Notes::load(path)?;
    let replied = notes.get(&n.id).is_some_and(|x| x.thread.iter().skip(start_len).any(|m| m.author == "agent"));
    let changed = edits_changed(&before.edits, &after.edits);
    let mut extra = Vec::new();
    let mut pictures = Vec::new();
    if after.preview != before.preview {
        let cur = findings_text(ws, t, Build::Current).unwrap_or_else(|| "?".into());
        let pre = findings_text(ws, t, Build::Preview).unwrap_or_else(|| "?".into());
        extra.push(format!("Preview built; findings current {cur} -> preview {pre}."));
        pictures = copy_pictures(ws, t, &changed, &run_dir);
    } else {
        extra.push("No preview was built.".into());
    }
    if after.lap_preview != before.lap_preview
        && let Some(p) = lap_text(ws, t, Build::Preview)
    {
        extra.push(format!("Robot on the preview: best {p} (current build {}).", lap_text(ws, t, Build::Current).unwrap_or_else(|| "not run".into())));
    }
    if after.data != before.data {
        extra.push("WARNING: the track's files in data/ changed during the run; nothing here should write them. Check git status.".into());
    }
    let text = trail(&outcome, replied, &changed, &extra, &ws.rel(&log), cfg.budget);
    post(path, &n.id, &text, changed.iter().filter(|c| c.what != "removed").map(|c| c.id.clone()).collect(), pictures)?;
    Ok(text)
}

fn post(path: &Path, id: &str, text: &str, edits: Vec<String>, pictures: Vec<String>) -> Result<(), String> {
    let mut notes = Notes::load(path)?;
    notes.post(id, Message { author: "watcher".into(), time: now_iso(), text: text.into(), edits, pictures }, None)?;
    notes.save(path)
}

pub fn run(ws: &Workspace, t: &TrackInfo, cfg: &Config) -> Result<(), String> {
    let path = ws.notes_path(t).ok_or("the track has no recipe, so no notes")?;
    let _lock = if cfg.dry_run { None } else { Some(Lock::take(&ws.editor_dir(&t.id).join("watch.lock"))?) };
    let mut skip: HashSet<(String, usize)> = if cfg.all { HashSet::new() } else { Notes::load(&path)?.waiting().map(key).collect() };
    outln!(
        "track-editor watch {}: {}; {} waiting note(s) left alone{}; agent `{}`, at most ${:.2} and {} a note; polling every {:.1} s (Ctrl+C stops)",
        t.id,
        ws.rel(&path),
        skip.len(),
        if cfg.all { "" } else { " (--all takes them too)" },
        cfg.command.first().map_or("", String::as_str),
        cfg.budget,
        minutes(cfg.timeout),
        cfg.poll.as_secs_f64()
    );
    loop {
        let notes = match Notes::load(&path) {
            Ok(n) => n,
            Err(e) => {
                outln!("{e} (waiting for a good file)");
                std::thread::sleep(cfg.poll);
                continue;
            }
        };
        match next(&notes, &skip) {
            Some(n) => {
                skip.insert(key(n));
                if cfg.dry_run {
                    let vars = variables(&t.id, n, cfg.budget, "out/track-editor/<id>/watch/<run>");
                    outln!("{} would run: {}", n.id, expand(&cfg.command, &vars).join(" "));
                    return Ok(());
                }
                outln!("{}: {} ({}), working", n.id, n.title, now_iso());
                match work(ws, t, cfg, &path, n) {
                    Ok(text) => outln!("{}: {text}", n.id),
                    Err(e) => outln!("{}: {e}", n.id),
                }
                skip.extend(Notes::load(&path).ok().and_then(|x| x.get(&n.id).map(key)));
                if cfg.once {
                    return Ok(());
                }
            }
            None if cfg.once || cfg.dry_run => {
                outln!("no note waiting");
                return Ok(());
            }
            None => std::thread::sleep(cfg.poll),
        }
    }
}

pub fn cli(ws: &Workspace, args: &[String]) -> Result<(), String> {
    let a = Args::parse(args)?;
    let id = a.positional.first().ok_or("watch needs a track: track-editor watch TRACK")?;
    let t = ws.tracks().into_iter().find(|t| &t.id == id).ok_or(format!("no track {id:?}"))?;
    run(ws, &t, &Config::parse(&a)?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::notes::Status;

    fn note(id: &str, author: &str, time: &str) -> Note {
        Note {
            id: id.into(),
            at: [0.0, 0.0],
            s: None,
            status: Status::Open,
            hold: false,
            created: time.into(),
            title: id.into(),
            thread: vec![Message { author: author.into(), time: time.into(), text: "fix it".into(), edits: vec![], pictures: vec![] }],
        }
    }

    #[test]
    fn the_oldest_waiting_note_comes_first_and_held_or_answered_ones_never() {
        let mut ns = Notes { notes: vec![note("n1", "jacob", "2026-11-29T10:00:00Z"), note("n2", "jacob", "2026-11-29T09:00:00Z"), note("n3", "agent", "2026-11-29T08:00:00Z")] };
        ns.notes.push(note("n4", "watcher", "2026-11-29T07:00:00Z"));
        let mut held = note("n5", "jacob", "2026-11-29T06:00:00Z");
        held.hold = true;
        ns.notes.push(held);
        let mut answered = note("n6", "jacob", "2026-11-29T05:00:00Z");
        answered.status = Status::Answered;
        ns.notes.push(answered);
        let mut skip = HashSet::new();
        assert_eq!(next(&ns, &skip).map(|n| n.id.as_str()), Some("n2"));
        skip.insert(key(&ns.notes[1]));
        assert_eq!(next(&ns, &skip).map(|n| n.id.as_str()), Some("n1"));
        skip.insert(key(&ns.notes[0]));
        assert!(next(&ns, &skip).is_none());
        ns.reply("n2", "still wrong", "jacob", vec![], None).unwrap();
        assert_eq!(next(&ns, &skip).map(|n| n.id.as_str()), Some("n2"), "a new message is a new turn");
    }

    #[test]
    fn the_command_gets_the_note() {
        let n = note("n7", "jacob", "t");
        let vars = variables("zandvoort", &n, 1.5, "out/x");
        let cmd: Vec<String> = ["claude", "-p", "{prompt}", "--max-budget-usd", "{budget}", "{note}@{track}"].map(String::from).to_vec();
        let e = expand(&cmd, &vars);
        assert_eq!(&e[3..], ["--max-budget-usd", "1.50", "n7@zandvoort"]);
        assert!(e[2].contains("note n7 on the track zandvoort") && e[2].contains("jacob: fix it") && !e[2].contains('\n') && !e[2].contains("{text}"), "{}", e[2]);
        assert_eq!(Config::default().command[0], "claude");
    }

    #[test]
    fn edits_that_changed() {
        let a = "[[edge]]\nid = \"e1\"\nside = \"left\"\npoints = [[0.0, 0.0], [1.0, 1.0]]\n\n[[edge]]\nid = \"e2\"\nside = \"left\"\npoints = [[0.0, 0.0], [1.0, 1.0]]\n";
        let b = "[[edge]]\nid = \"e1\"\nside = \"right\"\npoints = [[0.0, 0.0], [1.0, 1.0]]\n\n[[edge]]\nid = \"e3\"\nside = \"left\"\npoints = [[0.0, 0.0], [1.0, 1.0]]\n";
        let c = edits_changed(a, b);
        assert_eq!(c, vec![Change { id: "e1".into(), what: "changed" }, Change { id: "e3".into(), what: "new" }, Change { id: "e2".into(), what: "removed" }]);
        assert!(edits_changed(a, a).is_empty());
    }

    #[test]
    fn one_watch_a_track() {
        let dir = std::env::temp_dir().join(format!("watch-lock-{}", std::process::id()));
        let p = dir.join("watch.lock");
        let a = Lock::take(&p).unwrap();
        assert!(Lock::take(&p).unwrap_err().contains("one at a time"));
        drop(a);
        assert!(Lock::take(&p).is_ok());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_trail_says_what_happened() {
        let o = Outcome { code: Some(0), timed_out: false, elapsed: Duration::from_secs(125), log: "noise\n{\"type\":\"result\",\"num_turns\":9,\"total_cost_usd\":0.4}\n".into() };
        let t = trail(&o, true, &[Change { id: "e3".into(), what: "new" }], &["Preview built.".into()], "out/l.log", 5.0);
        assert_eq!(t, "Watcher: the agent ran 2 min 5 s (exit 0); 9 turns, $0.40 of at most $5.00. It replied above. Edits: e3 new. Preview built. Log: out/l.log");
        let late = Outcome { code: None, timed_out: true, elapsed: Duration::from_secs(1800), log: String::new() };
        let t = trail(&late, false, &[], &[], "l", 5.0);
        assert!(t.contains("stopped after 30 min 0 s") && t.contains("did not reply") && t.contains("No edits changed"), "{t}");
    }

    fn stub(dir: &Path, body_windows: &str, body_unix: &str) -> Vec<String> {
        if cfg!(windows) {
            let p = dir.join("agent.bat");
            std::fs::write(&p, format!("@echo off\r\n{body_windows}")).unwrap();
            vec![p.to_string_lossy().into_owned(), "{note}".into()]
        } else {
            let p = dir.join("agent.sh");
            std::fs::write(&p, body_unix).unwrap();
            vec!["sh".into(), p.to_string_lossy().into_owned(), "{note}".into()]
        }
    }

    #[test]
    fn a_slow_agent_is_stopped() {
        let dir = std::env::temp_dir().join(format!("watch-slow-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let cmd = stub(&dir, "echo started %1\r\nping -n 30 127.0.0.1 > nul\r\n", "echo started $1\nsleep 30\n");
        let vars = BTreeMap::from([("note", "n1".to_string())]);
        let o = run_agent(&expand(&cmd, &vars), &dir, &dir.join("a.log"), Duration::from_secs(2)).unwrap();
        assert!(o.timed_out && o.code.is_none() && o.elapsed < Duration::from_secs(25), "{o:?}");
        assert!(run_agent(&["no-such-agent-program-xyz".to_string()], &dir, &dir.join("b.log"), Duration::from_secs(5)).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_note_is_worked_end_to_end_with_a_stub_agent() {
        let root = std::env::temp_dir().join(format!("watch-e2e-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let ws = Workspace::at(&root);
        std::fs::create_dir_all(root.join("data/tracks/edits")).unwrap();
        let t = TrackInfo {
            id: "toy".into(),
            name: "Toy".into(),
            file: "tracks/toy.toml".into(),
            recipe: Some("data/tracks/import/toy.toml".into()),
            raw: None,
            has_raw: false,
            built: false,
            previewed: false,
            epsg: None,
            country: None,
            layout: None,
            frozen: false,
        };
        let notes_path = ws.notes_path(&t).unwrap();
        let edits_path = ws.edits_path(&t).unwrap();
        let mut ns = Notes::default();
        ns.add([1.0, 2.0], None, "The edge is off here", "jacob", None).unwrap();
        ns.save(&notes_path).unwrap();
        let next_edits = root.join("next.edits.toml");
        std::fs::write(&next_edits, "[[edge]]\nid = \"e9\"\nside = \"left\"\npoints = [[0.0, 0.0], [1.0, 1.0]]\n").unwrap();
        let reply = root.join("reply.toml");
        std::fs::write(&reply, "\n[[note.thread]]\nauthor = \"agent\"\ntime = \"2026-11-29T12:00:00Z\"\ntext = \"Moved the edge (e9).\"\nedits = [\"e9\"]\n").unwrap();
        let (n, e, r) = (notes_path.display(), edits_path.display(), reply.display());
        let x = next_edits.display();
        let cmd = stub(
            &root,
            &format!("echo working on %1 with %{NO_APPLY}%\r\ncopy /y \"{x}\" \"{e}\" > nul\r\ntype \"{r}\" >> \"{n}\"\r\n"),
            &format!("echo working on $1 with ${NO_APPLY}\ncp '{x}' '{e}'\ncat '{r}' >> '{n}'\n"),
        );
        let cfg = Config { command: cmd, timeout: Duration::from_secs(60), once: true, all: true, ..Config::default() };
        run(&ws, &t, &cfg).unwrap();
        let after = Notes::load(&notes_path).unwrap();
        let note = &after.notes[0];
        let authors: Vec<&str> = note.thread.iter().map(|m| m.author.as_str()).collect();
        assert_eq!(authors, ["jacob", "watcher", "agent", "watcher"], "{note:?}");
        let last = &note.thread[3];
        assert!(last.text.contains("It replied above.") && last.text.contains("Edits: e9 new.") && last.text.contains("No preview was built."), "{}", last.text);
        assert_eq!(last.edits, ["e9"]);
        let log = std::fs::read_to_string(root.join(last.text.rsplit("Log: ").next().unwrap())).unwrap();
        assert!(log.contains("working on n1 with 1"), "{log}");
        assert!(!note.waiting());
        assert!(!root.join("out/track-editor/toy/watch.lock").exists());
        let _ = std::fs::remove_dir_all(&root);
    }
}
