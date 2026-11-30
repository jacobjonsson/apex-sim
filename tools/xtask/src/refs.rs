use apex_evidence::provenance::git;
use apex_evidence::{Artifact, SourceKind};
use serde::Deserialize;
use serde_json::json;
use std::collections::BTreeMap;
use std::fs;
use super::{OUT, Outcome};
use super::perf::{self, Worse};

pub(crate) const REGISTRY: &str = "data/verify/references.toml";

#[derive(Debug, Default, Deserialize)]
struct Registry {
    #[serde(default)]
    reference: Vec<Entry>,
}

#[derive(Debug, Clone, Deserialize)]
struct Entry {
    id: String,
    path: String,
    #[serde(default = "file")]
    format: String,
    #[serde(default)]
    items: Vec<String>,
    kind: SourceKind,
    #[serde(default)]
    about: String,
}

fn file() -> String {
    "file".into()
}

#[derive(Debug, Clone, Default)]
pub(crate) struct Approved {
    pub(crate) commit: Option<String>,
}

impl Approved {
    pub(crate) fn of(reference_commit: Option<&str>) -> Self {
        Self { commit: reference_commit.map(String::from) }
    }

    pub(crate) fn text(&self, path: &str) -> Option<String> {
        let c = self.commit.as_deref()?;
        git(&["show", &format!("{c}:{path}")]).map(|t| t.replace("\r\n", "\n"))
    }

    pub(crate) fn short(&self) -> String {
        self.commit.as_deref().map_or("-".into(), |c| c[..c.len().min(10)].to_string())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Class {
    Tightened,
    Loosened,
    Shifted,
    Added,
    Removed,
    Changed,
}

impl Class {
    fn word(self) -> &'static str {
        match self {
            Class::Tightened => "tightened (an improvement)",
            Class::Loosened => "loosened (a regression accepted)",
            Class::Shifted => "shifted",
            Class::Added => "added",
            Class::Removed => "removed",
            Class::Changed => "changed",
        }
    }
}

#[derive(Debug, Clone)]
struct Change {
    class: Class,
    what: String,
}

fn change(class: Class, what: String) -> Change {
    Change { class, what }
}

pub(crate) fn check(approved: &Approved) -> Outcome {
    let log = format!("{OUT}/refs.log");
    let current_registry = fs::read_to_string(REGISTRY).ok();
    let approved_registry = approved.text(REGISTRY);
    let parse = |t: &Option<String>| t.as_deref().and_then(|t| toml::from_str::<Registry>(t).ok()).unwrap_or_default();
    let mut entries: BTreeMap<String, Entry> = BTreeMap::new();
    for e in parse(&approved_registry).reference.into_iter().chain(parse(&current_registry).reference) {
        entries.insert(e.id.clone(), e);
    }
    let mut review = Vec::new();
    if approved.commit.is_none() {
        review.push("no approved references: not a git checkout, or no `main` to read them from".into());
    }
    if current_registry.is_none() && approved_registry.is_none() {
        review.push(format!("no reference registry ({REGISTRY})"));
    }
    let mut changed: Vec<(Entry, Vec<Change>)> = Vec::new();
    if approved.commit.is_some() {
        for e in entries.values() {
            let c = if e.format == "scenario_specs" {
                scenario_dir(e, approved)
            } else if e.format == "robot_lap" {
                robot_lap_dir(e, approved)
            } else {
                let now = fs::read_to_string(&e.path).ok().map(|t| t.replace("\r\n", "\n"));
                let base = approved.text(&e.path);
                compare(e, base.as_deref(), now.as_deref())
            };
            if !c.is_empty() {
                changed.push((e.clone(), c));
            }
        }
    }
    let mut text = format!("references approved at {} (merge base with main); registry {REGISTRY}\n", approved.short());
    for (e, cs) in &changed {
        text += &format!("\n{} ({}, {:?}): {}\n", e.id, e.path, e.kind, e.about);
        for c in cs {
            text += &format!("  {}: {}\n", c.class.word(), c.what);
        }
    }
    let paths: Vec<String> = entries.values().map(|e| e.path.clone()).collect();
    if let (Some(c), false) = (&approved.commit, changed.is_empty()) {
        let mut args = vec!["diff".to_string(), c.clone(), "--".into()];
        args.extend(paths.iter().cloned());
        let args: Vec<&str> = args.iter().map(String::as_str).collect();
        text += &format!("\n$ git diff {} -- <references>\n{}\n", approved.short(), git(&args).unwrap_or_default());
    }
    let _ = fs::write(&log, &text);
    for (e, cs) in &changed {
        let mut counts: BTreeMap<&str, usize> = BTreeMap::new();
        for c in cs {
            *counts.entry(c.class.word()).or_default() += 1;
        }
        let first: Vec<String> = cs.iter().take(3).map(|c| format!("{} ({})", c.what, c.class.word().split(' ').next().unwrap_or(""))).collect();
        review.push(format!(
            "{} ({}) changed on this branch: {}{}; approve it in review (it becomes the reference once merged to main)",
            e.id,
            e.path,
            first.join("; "),
            if cs.len() > 3 { format!("; {} more in {log}", cs.len() - 3) } else { String::new() }
        ));
    }
    let line = if changed.is_empty() && review.is_empty() {
        format!("{} references unchanged since {} (main)", entries.len(), approved.short())
    } else if changed.is_empty() {
        review.first().cloned().unwrap_or_default()
    } else {
        format!("{} of {} references changed on this branch: {}", changed.len(), entries.len(), changed.iter().map(|(e, _)| e.id.as_str()).collect::<Vec<_>>().join(", "))
    };
    let details = json!({
        "registry": REGISTRY,
        "approved_at": approved.commit,
        "references": entries.values().map(|e| json!({ "id": e.id, "path": e.path, "kind": e.kind, "about": e.about })).collect::<Vec<_>>(),
        "changes": changed.iter().map(|(e, cs)| json!({ "id": e.id, "changes": cs.iter().map(|c| json!({ "class": format!("{:?}", c.class).to_lowercase(), "what": c.what })).collect::<Vec<_>>() })).collect::<Vec<_>>(),
    });
    Outcome { name: "refs", pass: true, numbers: details, line, log, review, evidence: vec![Artifact::new("registry", REGISTRY)], rerun: Some("cargo xtask verify --only refs".into()), inputs: json!({ "approved_at": approved.commit }), ..Outcome::default() }
}

fn compare(e: &Entry, base: Option<&str>, now: Option<&str>) -> Vec<Change> {
    match (base, now) {
        (None, None) => vec![change(Class::Removed, format!("{} is missing (not in the approved tree either)", e.path))],
        (None, Some(_)) => vec![change(Class::Added, format!("{} is new on this branch", e.path))],
        (Some(_), None) => vec![change(Class::Removed, format!("{} was deleted", e.path))],
        (Some(b), Some(n)) if b == n => Vec::new(),
        (Some(b), Some(n)) => match e.format.as_str() {
            "perf_baseline" => perf_baseline(b, n),
            "rust_items" => rust_items(&e.items, &super::comments::strip_unexempt(&e.path, b), &super::comments::strip_unexempt(&e.path, n)),
            _ => lines_changed(b, n),
        },
    }
}

fn scenario_dir(e: &Entry, approved: &Approved) -> Vec<Change> {
    let dir = e.path.trim_end_matches('/');
    let mut files: Vec<String> = approved
        .commit
        .as_deref()
        .and_then(|c| git(&["ls-tree", "-r", "--name-only", c, "--", &format!("{dir}/")]))
        .map(|t| t.lines().map(str::to_string).collect())
        .unwrap_or_default();
    files.extend(files_under(std::path::Path::new(dir)));
    files.sort();
    files.dedup();
    let mut out = Vec::new();
    for f in &files {
        let now = fs::read_to_string(f).ok().map(|t| t.replace("\r\n", "\n"));
        let base = approved.text(f);
        let spec = f.ends_with(".toml") && f.rsplit_once('/').is_some_and(|(d, _)| d == dir);
        let name = f.strip_prefix(&format!("{dir}/")).unwrap_or(f);
        match (base.as_deref(), now.as_deref()) {
            (None, None) => {}
            (None, Some(n)) if spec && asserts(n).is_some_and(|a| !a.is_empty()) => {
                let bands = asserts(n).map_or(0, |a| a.len());
                out.push(change(Class::Added, format!("{name}: a new scenario ({bands} assertions)")));
            }
            (None, Some(_)) => out.push(change(Class::Added, format!("{name} is new on this branch"))),
            (Some(_), None) => out.push(change(Class::Removed, format!("{name} was deleted"))),
            (Some(b), Some(n)) if b == n => {}
            (Some(b), Some(n)) if spec => out.extend(scenario_spec(name, b, n)),
            (Some(b), Some(n)) => out.extend(lines_changed(b, n).into_iter().map(|c| change(c.class, format!("{name}: {}", c.what)))),
        }
    }
    out
}

fn files_under(dir: &std::path::Path) -> Vec<String> {
    let mut out = Vec::new();
    let Ok(rd) = fs::read_dir(dir) else { return out };
    for e in rd.flatten() {
        let p = e.path();
        if p.is_dir() {
            out.extend(files_under(&p));
        } else {
            out.push(p.to_string_lossy().replace('\\', "/"));
        }
    }
    out
}

type Bands = BTreeMap<String, (Option<f64>, Option<f64>, String)>;

fn asserts(text: &str) -> Option<Bands> {
    let v: toml::Value = toml::from_str(text).ok()?;
    let num = |x: Option<&toml::Value>| x.and_then(|x| x.as_float().or_else(|| x.as_integer().map(|i| i as f64)));
    let mut out = BTreeMap::new();
    for a in v.get("assert").and_then(toml::Value::as_array).map_or(&[][..], |a| a.as_slice()) {
        let name = a.get("name").and_then(toml::Value::as_str).unwrap_or("?").to_string();
        out.insert(name, (num(a.get("min")), num(a.get("max")), a.get("source").and_then(toml::Value::as_str).unwrap_or("?").to_string()));
    }
    Some(out)
}

fn scenario_spec(name: &str, b: &str, n: &str) -> Vec<Change> {
    let (Some(ba), Some(na)) = (asserts(b), asserts(n)) else { return lines_changed(b, n) };
    let mut out = Vec::new();
    let show = |lo: Option<f64>, hi: Option<f64>| format!("[{}, {}]", lo.map_or("-".into(), |x| x.to_string()), hi.map_or("-".into(), |x| x.to_string()));
    for (a, &(lo, hi, ref src)) in &na {
        let Some(&(olo, ohi, ref osrc)) = ba.get(a) else {
            out.push(change(Class::Added, format!("{name}: assertion {a:?} {} ({src})", show(lo, hi))));
            continue;
        };
        if (olo, ohi) != (lo, hi) {
            let within = |l: Option<f64>, h: Option<f64>, ol: Option<f64>, oh: Option<f64>| ol.is_none_or(|ol| l.is_some_and(|l| l >= ol)) && oh.is_none_or(|oh| h.is_some_and(|h| h <= oh));
            let class = if within(lo, hi, olo, ohi) {
                Class::Tightened
            } else if within(olo, ohi, lo, hi) {
                Class::Loosened
            } else {
                Class::Shifted
            };
            out.push(change(class, format!("{name}: {a:?} {} -> {}", show(olo, ohi), show(lo, hi))));
        }
        if src != osrc {
            out.push(change(Class::Changed, format!("{name}: {a:?} source {osrc} -> {src}")));
        }
    }
    for a in ba.keys().filter(|a| !na.contains_key(*a)) {
        out.push(change(Class::Removed, format!("{name}: assertion {a:?} (no longer checked)")));
    }
    let strip = |t: &str| toml::from_str::<toml::Value>(t).ok().map(|mut v| {
        if let Some(t) = v.as_table_mut() {
            t.remove("assert");
        }
        v
    });
    let (sb, sn) = (strip(b), strip(n));
    if sb != sn {
        out.push(change(Class::Changed, format!("{name}: the scenario itself (start, inputs, conditions, ...): {}", lines_changed(b, n).into_iter().next().map_or(String::new(), |c| c.what))));
    }
    if out.is_empty() {
        out.extend(lines_changed(b, n).into_iter().map(|c| change(c.class, format!("{name}: {}", c.what))));
    }
    out
}

fn lines_changed(b: &str, n: &str) -> Vec<Change> {
    let gone: Vec<&str> = b.lines().filter(|l| !n.lines().any(|x| x == *l)).collect();
    let new: Vec<&str> = n.lines().filter(|l| !b.lines().any(|x| x == *l)).collect();
    if gone.is_empty() && new.is_empty() {
        return Vec::new();
    }
    let show = |v: &[&str], sign: char| v.iter().take(4).map(|l| format!("{sign}{}", l.trim())).collect::<Vec<_>>().join(" | ");
    vec![change(Class::Changed, format!("{} lines out, {} in: {} {}", gone.len(), new.len(), show(&gone, '-'), show(&new, '+')).trim().to_string())]
}

fn perf_baseline(b: &str, n: &str) -> Vec<Change> {
    let (Some(b), Some(n)) = (perf::parse_baselines(b), perf::parse_baselines(n)) else { return lines_changed(b, n) };
    let mut out = Vec::new();
    let key = |x: &perf::Baseline| format!("{} / {}", x.machine, x.track);
    for nb in &n {
        let Some(bb) = b.iter().find(|x| key(x) == key(nb)) else {
            out.push(change(Class::Added, format!("baseline for {} ({} metrics)", key(nb), nb.metrics.len())));
            continue;
        };
        for (m, &v) in &nb.metrics {
            match bb.metrics.get(m) {
                None => out.push(change(Class::Added, format!("{m} = {v} [{}]", key(nb)))),
                Some(&old) if old != v => {
                    let better = match perf::spec(m).worse {
                        Worse::Up => v < old,
                        Worse::Down => v > old,
                    };
                    out.push(change(if better { Class::Tightened } else { Class::Loosened }, format!("{m} {old} -> {v} [{}]", key(nb))));
                }
                Some(_) => {}
            }
        }
        for m in bb.metrics.keys().filter(|m| !nb.metrics.contains_key(*m)) {
            out.push(change(Class::Removed, format!("{m} [{}]", key(nb))));
        }
    }
    for bb in b.iter().filter(|x| !n.iter().any(|y| key(y) == key(x))) {
        out.push(change(Class::Removed, format!("baseline for {}", key(bb))));
    }
    out
}

pub(crate) fn targets_files(dir: &str, approved: Option<&Approved>) -> Vec<(String, String)> {
    let dir = dir.trim_end_matches('/');
    let names: Vec<String> = match approved {
        Some(a) => a.commit.as_deref().and_then(|c| git(&["ls-tree", "--name-only", c, "--", &format!("{dir}/")])).map(|t| t.lines().map(str::to_string).collect()).unwrap_or_default(),
        None => fs::read_dir(dir).map(|rd| rd.flatten().map(|e| format!("{dir}/{}", e.file_name().to_string_lossy())).collect()).unwrap_or_default(),
    };
    let mut out: Vec<(String, String)> = names
        .into_iter()
        .filter(|f| f.ends_with(".toml"))
        .filter_map(|f| {
            let text = match approved {
                Some(a) => a.text(&f),
                None => fs::read_to_string(&f).ok().map(|t| t.replace("\r\n", "\n")),
            }?;
            Some((f, text))
        })
        .collect();
    out.sort();
    out
}

pub(crate) fn approved_robot_lap(approved: &Approved, car: &str, track: &str) -> Option<(String, [f64; 2])> {
    targets_files(TARGETS, Some(approved)).into_iter().find(|(_, t)| targets_car(t).as_deref() == Some(car)).and_then(|(f, t)| Some((f, *robot_lap_windows(&t)?.get(track)?)))
}

pub(crate) const TARGETS: &str = "data/targets";

fn targets_car(text: &str) -> Option<String> {
    toml::from_str::<toml::Value>(text).ok()?.get("car")?.as_str().map(str::to_string)
}

fn robot_lap_dir(e: &Entry, approved: &Approved) -> Vec<Change> {
    let base: BTreeMap<String, String> = targets_files(&e.path, Some(approved)).into_iter().collect();
    let now: BTreeMap<String, String> = targets_files(&e.path, None).into_iter().collect();
    let mut out = Vec::new();
    for f in base.keys().chain(now.keys().filter(|f| !base.contains_key(*f))) {
        let (b, n) = (base.get(f).map_or("", String::as_str), now.get(f).map_or("", String::as_str));
        if b == n {
            continue;
        }
        let name = f.rsplit('/').next().unwrap_or(f);
        out.extend(robot_lap(b, n).into_iter().map(|c| change(c.class, format!("{name}: {}", c.what))));
    }
    out
}

fn robot_lap(b: &str, n: &str) -> Vec<Change> {
    let (Some(b), Some(n)) = (robot_lap_windows(b), robot_lap_windows(n)) else { return lines_changed(b, n) };
    let mut out = Vec::new();
    for (track, w) in &n {
        match b.get(track) {
            None => out.push(change(Class::Added, format!("{track} robot_lap [{}, {}]", w[0], w[1]))),
            Some(o) if o != w => {
                let (wo, wn) = (o[1] - o[0], w[1] - w[0]);
                let class = if wn > wo + 1e-9 {
                    Class::Loosened
                } else if wn < wo - 1e-9 {
                    Class::Tightened
                } else {
                    Class::Shifted
                };
                out.push(change(class, format!("{track} robot_lap [{}, {}] -> [{}, {}]", o[0], o[1], w[0], w[1])));
            }
            Some(_) => {}
        }
    }
    for track in b.keys().filter(|t| !n.contains_key(*t)) {
        out.push(change(Class::Removed, format!("{track} robot_lap (the lap time is no longer checked)")));
    }
    out
}

pub(crate) fn robot_lap_windows(text: &str) -> Option<BTreeMap<String, [f64; 2]>> {
    let v: toml::Value = toml::from_str(text).ok()?;
    let mut out = BTreeMap::new();
    for t in v.get("robot_lap").and_then(toml::Value::as_array).into_iter().flatten() {
        let (Some(id), Some(w)) = (t.get("track").and_then(toml::Value::as_str), t.get("lap_s").and_then(toml::Value::as_array)) else { continue };
        let w: Vec<f64> = w.iter().filter_map(|x| x.as_float().or_else(|| x.as_integer().map(|i| i as f64))).collect();
        if let [a, b] = w[..] {
            out.insert(id.to_string(), [a, b]);
        }
    }
    Some(out)
}

fn rust_items(items: &[String], b: &str, n: &str) -> Vec<Change> {
    let mut out = Vec::new();
    for item in items {
        match (rust_item(b, item), rust_item(n, item)) {
            (Some(x), Some(y)) if x == y => {}
            (Some(x), Some(y)) => {
                let what = lines_changed(&x, &y).into_iter().next().map_or(String::new(), |c| c.what);
                out.push(change(Class::Changed, format!("`{item}`: {what}")));
            }
            (None, Some(_)) => out.push(change(Class::Added, format!("`{item}`"))),
            (Some(_), None) => out.push(change(Class::Removed, format!("`{item}` (renamed or gone: update {REGISTRY})"))),
            (None, None) => out.push(change(Class::Removed, format!("`{item}` is in neither version: update {REGISTRY}"))),
        }
    }
    out
}

pub(crate) fn rust_item(text: &str, start: &str) -> Option<String> {
    let lines: Vec<&str> = text.lines().collect();
    let from = lines.iter().position(|l| l.trim_start().starts_with(start))?;
    let mut depth = 0i32;
    let mut opened = false;
    let mut out = Vec::new();
    for l in &lines[from..] {
        out.push(l.trim_end());
        let code = l.split("//").next().unwrap_or("");
        for ch in code.chars() {
            match ch {
                '(' | '[' | '{' => {
                    depth += 1;
                    opened = true;
                }
                ')' | ']' | '}' => depth -= 1,
                _ => {}
            }
        }
        let end = code.trim_end();
        if depth <= 0 && (end.ends_with(';') || (opened && end.ends_with('}'))) {
            break;
        }
    }
    Some(out.join("\n"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_cars_bands_and_reference_are_governed() {
        let root = super::super::root();
        let registry: Registry = toml::from_str(&fs::read_to_string(root.join(REGISTRY)).unwrap()).unwrap();
        let governed: Vec<&str> = registry.reference.iter().map(|e| e.path.as_str()).collect();
        let mut ungoverned = Vec::new();
        for dir in ["data/reference", "data/targets", "data/targets/validation", "data/targets/manoeuvres", "data/provenance"] {
            for entry in fs::read_dir(root.join(dir)).unwrap().flatten() {
                let name = entry.file_name().to_string_lossy().to_string();
                let path = format!("{dir}/{name}");
                if name.ends_with(".toml") && !governed.contains(&path.as_str()) {
                    ungoverned.push(path);
                }
            }
        }
        assert!(ungoverned.is_empty(), "add these to {REGISTRY}: {ungoverned:?}");
    }

    #[test]
    fn items_are_cut_out_whole() {
        let src = "pub const A: f64 = 1.0;\n/// doc\npub const B: [(&str, f64); 2] =\n    [(\"x\", 0.1), (\"y\", 0.2)];\npub fn spec(n: &str) -> u32 {\n    match n {\n        \"a\" => 1, // {\n        _ => 2,\n    }\n}\nfn after() {}\n";
        assert_eq!(rust_item(src, "pub const A").unwrap(), "pub const A: f64 = 1.0;");
        assert_eq!(rust_item(src, "pub const B").unwrap(), "pub const B: [(&str, f64); 2] =\n    [(\"x\", 0.1), (\"y\", 0.2)];");
        assert!(rust_item(src, "pub fn spec").unwrap().ends_with("    }\n}"));
        assert!(rust_item(src, "pub const C").is_none());
        let changed = rust_items(&["pub const B".into()], src, &src.replace("0.2", "0.3"));
        assert_eq!(changed.len(), 1);
        assert!(changed[0].what.contains("+[(\"x\", 0.1), (\"y\", 0.3)];"), "{}", changed[0].what);
    }

    #[test]
    fn windows_and_baselines_are_classified() {
        let lib = |w: &str| format!("car = \"cars/a.toml\"\n[[robot_lap]]\ntrack = \"zandvoort\"\nlap_s = {w}\n[[robot_lap]]\ntrack = \"x\"\n");
        let c = robot_lap(&lib("[120.94, 121.94]"), &lib("[120.5, 122.5]"));
        assert_eq!((c.len(), c[0].class), (1, Class::Loosened));
        assert_eq!(robot_lap(&lib("[120.94, 121.94]"), &lib("[121.0, 121.5]"))[0].class, Class::Tightened);
        assert_eq!(robot_lap(&lib("[120.94, 121.94]"), &lib("[121.94, 122.94]"))[0].class, Class::Shifted);
        assert_eq!(robot_lap(&lib("[120.94, 121.94]"), &lib("[120.94, 121.94]")).len(), 0);
        let added = robot_lap("", &lib("[120.94, 121.94]"));
        assert_eq!((added.len(), added[0].class), (1, Class::Added));
        assert_eq!(robot_lap(&lib("[120.94, 121.94]"), "car = \"cars/a.toml\"\n")[0].class, Class::Removed);
        let base = "[[baseline]]\nmachine = \"m\"\ntrack = \"t\"\nsaved = \"d\"\ncommit = \"c\"\n[baseline.metrics]\n\"perf.fps\" = 240.0\n\"perf.physics_busy_p50_us\" = 50.0\n";
        let c = perf_baseline(base, &base.replace("240.0", "200.0").replace("50.0", "40.0"));
        let class = |m: &str| c.iter().find(|x| x.what.contains(m)).map(|x| x.class);
        assert_eq!(class("perf.fps"), Some(Class::Loosened), "lower fps accepted: a regression");
        assert_eq!(class("physics_busy"), Some(Class::Tightened), "less physics time: an improvement");
        let other = base.replace("machine = \"m\"", "machine = \"n\"");
        let c = perf_baseline(base, &format!("{base}\n{}", other));
        assert!(c.iter().any(|x| x.class == Class::Added && x.what.contains("n / t")), "{c:?}");
    }

    #[test]
    fn scenario_bands_are_classified() {
        let spec = |lo: &str, hi: &str, src: &str| format!("name = \"x\"\nlimit = 5.0\n[[assert]]\nname = \"a\"\nmin = {lo}\nmax = {hi}\nsource = \"{src}\"\n[[assert]]\nname = \"b\"\nmax = 0\nsource = \"policy\"\n");
        let base = spec("1.0", "2.0", "estimated");
        let class = |n: &str| scenario_spec("x.toml", &base, n).iter().map(|c| c.class).collect::<Vec<_>>();
        assert_eq!(class(&spec("1.2", "2.0", "estimated")), [Class::Tightened]);
        assert_eq!(class(&spec("0.5", "2.0", "estimated")), [Class::Loosened]);
        assert_eq!(class(&spec("1.5", "2.5", "estimated")), [Class::Shifted]);
        assert_eq!(class(&spec("1.0", "2.0", "measured")), [Class::Changed]);
        assert_eq!(class(&base.replace("limit = 5.0", "limit = 6.0")), [Class::Changed]);
        assert_eq!(class(&base.replace("max = 0\n", "max = 1\n")), [Class::Loosened]);
        assert_eq!(class(&base.replace("[[assert]]\nname = \"b\"\nmax = 0\nsource = \"policy\"\n", "")), [Class::Removed]);
        assert!(class(&base).is_empty());
        assert_eq!(class(&base.replace("max = 0\n", "")), [Class::Loosened]);
    }

    #[test]
    fn governed_items_are_found_whole() {
        let props = include_str!("../../props/src/lib.rs").replace("
", "
");
        let item = rust_item(&props, "pub static PROPERTIES").expect("the properties");
        assert!(item.trim_end().ends_with("];") && item.contains("name: \"standstill\""), "{}", &item[item.len().saturating_sub(200)..]);
        let inv = include_str!("../../../crates/vehicle/src/invariants.rs").replace("
", "
");
        let item = rust_item(&inv, "impl Default for Limits").expect("the limits");
        assert!(item.contains("max_speed: 150.0") && item.trim_end().ends_with('}'), "{item}");
    }

    #[test]
    fn missing_and_new_files() {
        let e = Entry { id: "x".into(), path: "a.toml".into(), format: file(), items: vec![], kind: SourceKind::Policy, about: String::new() };
        assert_eq!(compare(&e, None, Some("a"))[0].class, Class::Added);
        assert_eq!(compare(&e, Some("a"), None)[0].class, Class::Removed);
        assert!(compare(&e, Some("a\nb"), Some("a\nb")).is_empty());
        assert_eq!(compare(&e, Some("a\nb"), Some("a\nc"))[0].class, Class::Changed);
    }
}
