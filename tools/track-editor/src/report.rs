use crate::api::{Entry, Server};
use crate::cli::{Args, Centre, DEFAULT_OVERLAYS, Pic, canvas, grid_of_pixels, write_png};
use crate::draw::{Canvas, Rgba};
use crate::geometry::Built;
use crate::render::Overlay;
use crate::tiles::{Layer, View};
use crate::workspace::Build;
use apex_evidence::{Artifact, Check, Metric, Provenance, Report, Source, SourceKind, Status, Threshold};
use apex_track::checks::{self, Outcome, Wall};
use apex_track::validate::{self, Limits, Severity};
use serde_json::{Value, json};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

pub const USAGE: &str = "usage: track-editor report TRACK [--build current|preview] [--check ID[,ID...]] [--from S --to S]
    [--pictures N] [--every 100] [--inset 1.2] [--out DIR]
  every located check of a build (the findings, the geometry checks, start, grid and pit placement,
  boundaries, the terrain edge, barriers, the robot's racing line) as one verification result
  (out/track-editor/<id>/report/result.json), each problem with its lap distance, grid E,N,
  a picture and the command that reruns just it; map.png, coverage.txt, report.txt.
  --check: a check's id (geometry.crack), its family (line) or its name (grid_slot); --list lists them";

const MAP_PX: usize = 2000;
const MAP_MARGIN: f64 = 60.0;
const PICTURE_PX: usize = 800;
const PICTURE_MIN: f64 = 60.0;
const PICTURE_MAX: f64 = 300.0;
const PICTURE_ROOM: f64 = 40.0;
const PICTURES: usize = 24;
const RERUN_ROOM: f64 = 10.0;
const SEGMENT: f64 = 100.0;
const SHOWN: usize = 40;
const FAIL: Rgba = [0xe5, 0x48, 0x4d, 255];
const WARN: Rgba = [0xe0, 0xa0, 0x30, 255];
const INFO: Rgba = [0x5f, 0xa3, 0xdc, 255];
const HALO: Rgba = [0, 0, 0, 220];
const MEASURED_KINDS: [&str; 5] = ["unmeasured_edge", "edge_off_measurement", "width_off_measurement", "fit_residual", "despiked"];

#[derive(Debug, Clone)]
pub struct Spec {
    pub id: String,
    pub what: String,
    pub unit: &'static str,
    pub source: String,
    pub covered: Vec<bool>,
    pub skipped: Option<String>,
    pub note: Option<String>,
}

#[derive(Debug, Clone)]
pub struct Item {
    pub id: String,
    pub check: String,
    pub severity: Severity,
    pub s_from: f64,
    pub s_to: f64,
    pub side: Option<&'static str>,
    pub at: [f64; 2],
    pub value: f64,
    pub limit: Option<f64>,
    pub message: String,
    pub picture: Option<PathBuf>,
}

#[derive(Debug, Clone)]
pub struct Range {
    pub from: f64,
    pub to: f64,
    pub length: f64,
}

impl Range {
    pub fn holds(&self, s: f64) -> bool {
        (s - self.from).rem_euclid(self.length) <= (self.to - self.from).rem_euclid(self.length)
    }

    pub fn meets(&self, from: f64, to: f64) -> bool {
        let other = Range { from, to, length: self.length };
        self.holds(from) || self.holds(to) || other.holds(self.from)
    }
}

#[derive(Debug, Clone, Default)]
pub struct Selection {
    pub checks: Vec<String>,
}

impl Selection {
    pub fn wants(&self, id: &str) -> bool {
        self.checks.is_empty()
            || self.checks.iter().any(|c| {
                let (family, name) = id.split_once('.').unwrap_or((id, ""));
                c == id || c == family || c == name
            })
    }

    pub fn wants_family(&self, family: &str, ids: impl IntoIterator<Item = String>) -> bool {
        self.checks.is_empty() || ids.into_iter().any(|id| id.starts_with(&format!("{family}.")) && self.wants(&id))
    }
}

fn severity_of(s: &str) -> Severity {
    match s {
        "fail" => Severity::Fail,
        "warn" => Severity::Warn,
        _ => Severity::Info,
    }
}

fn status_word(s: Severity) -> &'static str {
    s.name()
}

fn colour(s: Severity) -> Rgba {
    match s {
        Severity::Fail => FAIL,
        Severity::Warn => WARN,
        Severity::Info => INFO,
    }
}

fn r2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn from_outcome(o: &Outcome) -> (Spec, Vec<Item>) {
    let spec = Spec { id: o.check.id(), what: o.check.what().into(), unit: o.check.unit(), source: o.check.source().into(), covered: o.covered.clone(), skipped: None, note: o.note.clone() };
    let items = o
        .problems
        .iter()
        .map(|p| Item {
            id: String::new(),
            check: o.check.id(),
            severity: p.severity,
            s_from: p.s,
            s_to: p.s_to,
            side: p.side.map(checks::side_name),
            at: [p.at.x, p.at.y],
            value: p.value,
            limit: (p.limit != 0.0).then_some(p.limit),
            message: p.message.clone(),
            picture: None,
        })
        .collect();
    (spec, items)
}

fn editor_findings(server: &Server, e: &Entry, b: &Built) -> Result<(Vec<Spec>, Vec<Item>), String> {
    let v = crate::findings::findings(&server.ws, &e.info, b.build)?;
    let n = b.track.stations().len();
    let measured = !v["csv"].is_null();
    let origin = b.origin();
    let specs = crate::findings::KINDS
        .iter()
        .map(|(kind, what)| {
            let needs_csv = MEASURED_KINDS.contains(kind) && !measured;
            Spec {
                id: format!("findings.{kind}"),
                what: (*what).into(),
                unit: "",
                source: "tools/track-editor/src/findings.rs (docs/TRACK_EDITOR.md, Findings)".into(),
                covered: vec![!needs_csv; n],
                skipped: needs_csv.then(|| "not checked: the build has no stations.csv (rebuild it with track-editor build)".to_string()),
                note: None,
            }
        })
        .collect();
    let items = v["findings"]
        .as_array()
        .into_iter()
        .flatten()
        .map(|f| Item {
            id: String::new(),
            check: format!("findings.{}", f["kind"].as_str().unwrap_or("")),
            severity: severity_of(f["severity"].as_str().unwrap_or("")),
            s_from: f["s_from"].as_f64().unwrap_or(0.0),
            s_to: f["s_to"].as_f64().unwrap_or(0.0),
            side: match f["side"].as_str() {
                Some("left") => Some("left"),
                Some("right") => Some("right"),
                _ => None,
            },
            at: [f["at"][0].as_f64().unwrap_or(0.0) - origin[0], f["at"][1].as_f64().unwrap_or(0.0) - origin[1]],
            value: f["value"].as_f64().unwrap_or(0.0),
            limit: None,
            message: f["message"].as_str().unwrap_or("").to_string(),
            picture: None,
        })
        .collect();
    Ok((specs, items))
}

fn geometry(b: &Built) -> (Vec<Spec>, Vec<Item>) {
    let report = b.track.validate(&Limits::default());
    let n = b.track.stations().len();
    let specs = validate::KINDS
        .iter()
        .map(|k| Spec { id: format!("geometry.{}", k.name()), what: k.what().into(), unit: k.unit(), source: "crates/track/src/validate.rs, Limits::default (docs/adr/track/validate-geometry-and-surface-checks.md)".into(), covered: vec![true; n], skipped: None, note: None })
        .collect();
    let items = report
        .findings
        .iter()
        .map(|f| {
            let s = b.track.locate(f.at, None).s;
            let many = if f.count > 1 { format!(", {} like it within reach", f.count) } else { String::new() };
            Item {
                id: String::new(),
                check: format!("geometry.{}", f.kind.name()),
                severity: f.severity,
                s_from: s,
                s_to: s,
                side: None,
                at: [f.at.x, f.at.y],
                value: f.value,
                limit: Some(f.limit),
                message: format!("{} mesh: {} {:.4} {} (limit {:.4}){many}", f.mesh, f.kind.what(), f.value, f.kind.unit(), f.limit),
                picture: None,
            }
        })
        .collect();
    (specs, items)
}

fn walls(b: &Built) -> Vec<Wall<'_>> {
    b.scenery.barrier.iter().map(|w| Wall { kind: w.kind, solid: w.solid, points: &w.points }).collect()
}

pub fn gather(server: &Server, e: &Entry, b: &Built, sel: &Selection, inset: f64) -> Result<(Vec<Spec>, Vec<Item>), String> {
    let (mut specs, mut items) = (Vec::new(), Vec::new());
    let mut take = |(s, i): (Vec<Spec>, Vec<Item>)| {
        specs.extend(s);
        items.extend(i);
    };
    let ids = |names: &[&str], family: &str| names.iter().map(|n| format!("{family}.{n}")).collect::<Vec<_>>();
    if sel.wants_family("findings", ids(&crate::findings::KINDS.map(|k| k.0), "findings")) {
        take(editor_findings(server, e, b)?);
    }
    if sel.wants_family("geometry", validate::KINDS.iter().map(|k| format!("geometry.{}", k.name()))) {
        take(geometry(b));
    }
    let t = &b.track;
    let wanted = |c: checks::Check| sel.wants(&c.id());
    let mut outcomes: Vec<Outcome> = Vec::new();
    if [checks::Check::StartLine, checks::Check::GridSlot, checks::Check::PitBox].into_iter().any(wanted) {
        outcomes.extend(checks::placement(t));
    }
    if [checks::Check::SelfOverlap, checks::Check::CentreOffAsphalt, checks::Check::CentreHeight].into_iter().any(wanted) {
        outcomes.extend(checks::boundary(t));
    }
    if wanted(checks::Check::TerrainStep) {
        outcomes.push(checks::terrain_steps(t));
    }
    let w = walls(b);
    if wanted(checks::Check::BarrierOnTrack) {
        outcomes.push(checks::barriers(t, &w));
    }
    if [checks::Check::LineOffTrack, checks::Check::LineJump, checks::Check::LineKink, checks::Check::LineThroughBarrier].into_iter().any(wanted) {
        let line = checks::racing_line(t, inset);
        outcomes.extend(checks::line_checks(t, &line, &w));
    }
    for o in &outcomes {
        let (spec, found) = from_outcome(o);
        take((vec![spec], found));
    }
    specs.retain(|s| sel.wants(&s.id));
    items.retain(|i| sel.wants(&i.check));
    Ok((specs, items))
}

fn number(items: &mut [Item]) {
    items.sort_by(|a, b| a.s_from.total_cmp(&b.s_from).then_with(|| a.check.cmp(&b.check)));
    for (k, it) in items.iter_mut().enumerate() {
        it.id = format!("p{}", k + 1);
    }
}

fn pixel(v: &View, at: [f64; 2]) -> [f64; 2] {
    [(at[0] - v.x0) / v.res - 0.5, (v.y1 - at[1]) / v.res - 0.5]
}

fn ring(c: &mut Canvas, at: [f64; 2], r: f64, width: f64, col: Rgba) {
    let pts: Vec<[f64; 2]> = (0..=48).map(|k| k as f64 / 48.0 * std::f64::consts::TAU).map(|a| [at[0] + r * a.cos(), at[1] + r * a.sin()]).collect();
    c.polyline(&pts, width, col);
}

fn mark(c: &mut Canvas, v: &View, items: &[Item], focus: Option<&str>, radius: f64, labels: bool) {
    let mut order: Vec<&Item> = items.iter().collect();
    order.sort_by_key(|i| i.severity);
    for it in order {
        let p = pixel(v, it.at);
        if p[0] < -radius || p[1] < -radius || p[0] > v.w as f64 + radius || p[1] > v.h as f64 + radius {
            continue;
        }
        let focused = focus == Some(it.id.as_str());
        c.disc(p, radius + 2.0, HALO);
        c.disc(p, radius, colour(it.severity));
        if focused {
            ring(c, p, 4.0 * radius, 3.0, HALO);
            ring(c, p, 4.0 * radius, 2.0, colour(it.severity));
        }
        if labels && (focused || it.severity >= Severity::Warn) {
            c.text(p[0] + radius + 3.0, p[1] - 5.0, 2.0, &it.id.to_uppercase(), [255, 255, 255, 255], Some(HALO));
        }
    }
}

fn layers(e: &Entry) -> Vec<Layer> {
    if e.photo.is_some() { vec![Layer::Photo] } else { vec![Layer::Heightmap] }
}

fn map(server: &Server, e: &Entry, b: &Built, items: &[Item], out: &Path) -> Result<View, String> {
    let st = b.track.stations();
    let (lo, hi) = st.iter().fold(([f64::MAX; 2], [f64::MIN; 2]), |(lo, hi), q| ([lo[0].min(q.centre.x), lo[1].min(q.centre.y)], [hi[0].max(q.centre.x), hi[1].max(q.centre.y)]));
    let size = (hi[0] - lo[0]).max(hi[1] - lo[1]) + 2.0 * MAP_MARGIN;
    let pic = Pic { centre: Centre::Frame([0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])]), size, px: MAP_PX, layers: layers(e), overlays: vec![Overlay::Track, Overlay::Barriers, Overlay::Pit] };
    let (mut c, view) = canvas(server, e, b, None, &pic)?;
    mark(&mut c, &view, items, None, 5.0, true);
    write_png(&c, out)?;
    Ok(view)
}

fn picture(server: &Server, e: &Entry, b: &Built, items: &[Item], it: &Item, out: &Path) -> Result<View, String> {
    let stretch = (it.s_to - it.s_from).rem_euclid(b.track.length());
    let size = (stretch + PICTURE_ROOM).clamp(PICTURE_MIN, PICTURE_MAX);
    let pic = Pic { centre: Centre::Frame(it.at), size, px: PICTURE_PX, layers: layers(e), overlays: DEFAULT_OVERLAYS.to_vec() };
    let (mut c, view) = canvas(server, e, b, None, &pic)?;
    mark(&mut c, &view, items, Some(&it.id), 4.0, true);
    write_png(&c, out)?;
    Ok(view)
}

pub struct Command {
    pub track: String,
    pub build: Build,
}

impl Command {
    fn base(&self) -> String {
        let build = if self.build == Build::Preview { " --build preview" } else { "" };
        format!("cargo run --release -p apex-track-editor -- report {}{build}", self.track)
    }

    pub fn check(&self, id: &str) -> String {
        format!("{} --check {id}", self.base())
    }

    pub fn stretch(&self, id: &str, from: f64, to: f64) -> String {
        format!("{} --from {:.0} --to {:.0}", self.check(id), from, to)
    }

    fn editor(&self, sub: &str, rest: &str) -> String {
        let build = if self.build == Build::Preview { " --build preview" } else { "" };
        format!("cargo run --release -p apex-track-editor -- {sub} {} {rest}{build}", self.track)
    }
}

fn item_json(it: &Item, cmd: &Command, origin: [f64; 2], corner: Option<&str>, ws: &crate::workspace::Workspace) -> Value {
    let grid = [it.at[0] + origin[0], it.at[1] + origin[1]];
    json!({
        "id": it.id,
        "check": it.check,
        "severity": status_word(it.severity),
        "s_from": r2(it.s_from),
        "s_to": r2(it.s_to),
        "side": it.side,
        "corner": corner,
        "at": [r2(it.at[0]), r2(it.at[1])],
        "grid": [r2(grid[0]), r2(grid[1])],
        "value": it.value,
        "limit": it.limit,
        "message": it.message,
        "picture": it.picture.as_ref().map(|p| ws.rel(p)),
        "rerun": cmd.stretch(&it.check, it.s_from - RERUN_ROOM, it.s_to + RERUN_ROOM),
        "where": cmd.editor("where", &format!("{:.2},{:.2}", grid[0], grid[1])),
        "render": cmd.editor("render", &format!("--grid {:.2},{:.2} --size 80 out/track-editor/{}/{}.png", grid[0], grid[1], cmd.track, it.id)),
    })
}

fn item_line(it: &Item, origin: [f64; 2], corner: Option<&str>) -> String {
    format!(
        "{:>5} {:<4} {:<34} s {:>7.1}..{:<7.1} {:<5} E {:.2} N {:.2}{}  {}",
        it.id,
        status_word(it.severity),
        it.check,
        it.s_from,
        it.s_to,
        it.side.unwrap_or("-"),
        it.at[0] + origin[0],
        it.at[1] + origin[1],
        corner.map_or(String::new(), |c| format!(" ({c})")),
        it.message
    )
}

pub struct Segment {
    pub from: f64,
    pub to: f64,
    pub checked: usize,
    pub worst: Option<Severity>,
    pub items: Vec<String>,
}

pub fn segments(specs: &[Spec], items: &[Item], stations: &[f64], length: f64, every: f64, range: Option<&Range>) -> Vec<Segment> {
    let count = (length / every).ceil().max(1.0) as usize;
    (0..count)
        .map(|k| (k as f64 * every, ((k + 1) as f64 * every).min(length)))
        .filter(|&(from, to)| range.is_none_or(|r| r.meets(from, to)))
        .map(|(from, to)| {
            let inside: Vec<usize> = (0..stations.len()).filter(|&i| stations[i] >= from && stations[i] < to).collect();
            let checked = specs.iter().filter(|s| inside.iter().any(|&i| s.covered.get(i).copied().unwrap_or(false))).count();
            let seg = Range { from, to: (to - 1e-9).max(from), length };
            let here: Vec<&Item> = items.iter().filter(|it| seg.meets(it.s_from, it.s_to)).collect();
            Segment { from, to, checked, worst: here.iter().map(|it| it.severity).max(), items: here.iter().map(|it| it.id.clone()).collect() }
        })
        .collect()
}

fn coverage_text(segs: &[Segment], specs: usize, b: &Built) -> String {
    let mut t = format!("{:>12}  {:<22} {:>9}  {:<5}  problems\n", "s [m]", "corner", "checks", "worst");
    for g in segs {
        let corner = b.corner_at(0.5 * (g.from + g.to)).map_or("", |n| n.name.as_str());
        let _ = writeln!(t, "{:>5.0}..{:<5.0}  {:<22} {:>4}/{:<4}  {:<5}  {}", g.from, g.to, corner, g.checked, specs, g.worst.map_or("-", status_word), g.items.join(" "));
    }
    t
}

fn station_mask(stations: &[f64], range: Option<&Range>) -> Vec<bool> {
    stations.iter().map(|&s| range.is_none_or(|r| r.holds(s))).collect()
}

fn covered_words(covered: &[bool], mask: &[bool]) -> String {
    let total = mask.iter().filter(|m| **m).count();
    let n = covered.iter().zip(mask).filter(|(c, m)| **c && **m).count();
    format!("{n} of {total} stations ({:.1} %)", 100.0 * coverage_share(covered, mask))
}

fn coverage_share(covered: &[bool], mask: &[bool]) -> f64 {
    let total = mask.iter().filter(|m| **m).count();
    if total == 0 {
        return 0.0;
    }
    covered.iter().zip(mask).filter(|(c, m)| **c && **m).count() as f64 / total as f64
}

struct Context<'a> {
    cmd: &'a Command,
    b: &'a Built,
    mask: &'a [bool],
    map: &'a str,
    ws: &'a crate::workspace::Workspace,
    inset: f64,
}

fn check_of(spec: &Spec, items: &[&Item], cx: &Context) -> Check {
    let Context { cmd, b, mask, map, ws, inset } = *cx;
    let origin = b.origin();
    let corner = |s: f64| b.corner_at(s).map(|n| n.name.as_str());
    let count = |sev: Severity| items.iter().filter(|i| i.severity == sev).count();
    let (fail, warn, info) = (count(Severity::Fail), count(Severity::Warn), count(Severity::Info));
    let share = coverage_share(&spec.covered, mask);
    let mut c = Check::new(format!("track.{}.{}", cmd.track, spec.id));
    let source = Source::new(SourceKind::Policy, spec.source.clone()).note(spec.what.clone());
    c.metrics.push(Metric::judged("fail", Some(fail as f64), "problems", Threshold::at_most(0.0, source)));
    c.metrics.push(Metric::info("warn", Some(warn as f64), "problems"));
    c.metrics.push(Metric::info("info", Some(info as f64), "problems"));
    c.metrics.push(Metric::info("coverage", Some(r2(100.0 * share)), "% of stations"));
    if let Some(worst) = items.iter().max_by(|a, b| a.severity.cmp(&b.severity).then(a.value.abs().total_cmp(&b.value.abs()))) {
        c.metrics.push(Metric::info("worst", Some(worst.value), spec.unit));
    }
    if let Some(why) = &spec.skipped {
        c.review.push(why.clone());
    }
    c.inputs = json!({ "track": cmd.track, "build": cmd.build.name(), "file": b.track.name(), "line_inset": spec.id.starts_with("line.").then_some(inset) });
    let lines: Vec<String> = items.iter().filter(|i| i.severity == Severity::Fail).map(|i| {
        let pic = i.picture.as_ref().map_or(String::new(), |p| format!("\n    picture: {}", ws.rel(p)));
        format!("{}{pic}\n    rerun: {}", item_line(i, origin, corner(i.s_from)), cmd.stretch(&i.check, i.s_from - RERUN_ROOM, i.s_to + RERUN_ROOM))
    }).collect();
    if !lines.is_empty() {
        c.failure = Some(lines.join("\n"));
    }
    c.evidence = items.iter().filter_map(|i| i.picture.as_ref()).map(|p| Artifact::new("shot", ws.rel(p))).collect();
    if !items.is_empty() {
        c.evidence.push(Artifact::new("shot", map));
    }
    c.rerun = Some(cmd.check(&spec.id));
    c.details = json!({
        "what": spec.what,
        "note": spec.note,
        "problems": items.iter().map(|i| item_json(i, cmd, origin, corner(i.s_from), ws)).collect::<Vec<_>>(),
    });
    c.settle(false);
    let skipped = spec.skipped.as_deref().map_or(String::new(), |w| format!(" ({w})"));
    let note = spec.note.as_deref().map_or(String::new(), |n| format!(" ({n})"));
    c.summary = if items.is_empty() {
        format!("{}: nothing found over {}{note}{skipped}", spec.what, covered_words(&spec.covered, mask))
    } else {
        format!("{fail} fail, {warn} warn, {info} info over {}: {}{note}{skipped}", covered_words(&spec.covered, mask), spec.what)
    };
    c
}

fn list_checks() {
    outln!("checks (id: what), by family; --check takes an id, a family or a name");
    for (kind, what) in crate::findings::KINDS {
        outln!("  findings.{kind}: {what}");
    }
    for k in validate::KINDS {
        outln!("  geometry.{}: {}", k.name(), k.what());
    }
    for c in checks::CHECKS {
        outln!("  {}: {}", c.id(), c.what());
    }
}

pub fn cli(server: &Server, args: &[String]) -> Result<(), String> {
    let a = Args::parse(args)?;
    if a.has("--help") {
        outln!("{USAGE}");
        return Ok(());
    }
    if a.has("--list") {
        list_checks();
        return Ok(());
    }
    a.only(&["--build", "--check", "--from", "--to", "--pictures", "--every", "--inset", "--out"])?;
    let started = std::time::Instant::now();
    let started_utc = apex_evidence::utc_now();
    let id = a.positional.first().ok_or(USAGE)?.clone();
    let e = server.entry(&id).map_err(|_| format!("no track {id:?}"))?;
    let build = Build::parse(a.get("--build"))?;
    let b = crate::section::built(&server.ws, &e.info, build)?;
    let length = b.track.length();
    let range = match (a.num("--from")?, a.num("--to")?) {
        (Some(f), Some(t)) => Some(Range { from: f.rem_euclid(length), to: t.rem_euclid(length), length }),
        (None, None) => None,
        _ => return Err("report: --from and --to together".into()),
    };
    let sel = Selection { checks: a.get("--check").map(|c| c.split(',').map(|x| x.trim().to_string()).filter(|x| !x.is_empty()).collect()).unwrap_or_default() };
    for c in &sel.checks {
        let known = crate::findings::KINDS.iter().any(|k| c == k.0 || *c == format!("findings.{}", k.0) || c == "findings")
            || validate::KINDS.iter().any(|k| c == k.name() || *c == format!("geometry.{}", k.name()) || c == "geometry")
            || checks::CHECKS.iter().any(|k| c == k.name() || *c == k.id() || c == k.family());
        if !known {
            return Err(format!("--check {c}: no such check (track-editor report --list)"));
        }
    }
    let inset = a.num("--inset")?.unwrap_or(checks::LINE_INSET);
    let every = a.num("--every")?.unwrap_or(SEGMENT).max(10.0);
    let partial = !sel.checks.is_empty() || range.is_some();
    let dir = a.get("--out").map(PathBuf::from).unwrap_or_else(|| server.ws.editor_dir(&e.info.id).join(if partial { "report/rerun" } else { "report" }));
    let pictures = a.num("--pictures")?.map_or(PICTURES, |n| n.max(0.0) as usize);
    let (specs, mut items) = gather(server, &e, &b, &sel, inset)?;
    if let Some(r) = &range {
        items.retain(|i| r.meets(i.s_from, i.s_to));
    }
    number(&mut items);
    let shots = dir.join("at");
    if shots.is_dir() {
        std::fs::remove_dir_all(&shots).map_err(|err| format!("{}: {err}", shots.display()))?;
    }
    std::fs::create_dir_all(&dir).map_err(|err| format!("{}: {err}", dir.display()))?;
    let mut order: Vec<usize> = (0..items.len()).filter(|&k| items[k].severity >= Severity::Warn).collect();
    order.sort_by(|&x, &y| items[y].severity.cmp(&items[x].severity).then(items[x].s_from.total_cmp(&items[y].s_from)));
    let all = items.clone();
    for &k in order.iter().take(pictures) {
        let out = shots.join(format!("{}-{}.png", items[k].id, items[k].check.replace('.', "-")));
        match picture(server, &e, &b, &all, &items[k], &out) {
            Ok(_) => items[k].picture = Some(out),
            Err(err) => eprintln!("picture {}: {err}", items[k].id),
        }
    }
    let map_path = dir.join("map.png");
    let map_view = map(server, &e, &b, &items, &map_path)?;
    let map_rel = server.ws.rel(&map_path);
    let cmd = Command { track: e.info.id.clone(), build };
    let stations: Vec<f64> = b.track.stations().iter().map(|q| q.s).collect();
    let mask = station_mask(&stations, range.as_ref());
    let cx = Context { cmd: &cmd, b: &b, mask: &mask, map: &map_rel, ws: &server.ws, inset };
    let checks_out: Vec<Check> = specs
        .iter()
        .map(|s| {
            let mine: Vec<&Item> = items.iter().filter(|i| i.check == s.id).collect();
            check_of(s, &mine, &cx)
        })
        .collect();
    let segs = segments(&specs, &items, &stations, length, every, range.as_ref());
    let coverage = coverage_text(&segs, specs.len(), &b);
    let config = json!({
        "track": e.info.id, "build": build.name(), "checks": sel.checks, "from": range.as_ref().map(|r| r.from), "to": range.as_ref().map(|r| r.to),
        "line_inset": inset, "segment": every, "pictures": pictures, "length": r2(length),
        "map": { "path": map_rel, "pixels": grid_of_pixels(&map_view) },
        "coverage": segs.iter().map(|g| json!({ "from": g.from, "to": g.to, "checks": g.checked, "worst": g.worst.map(status_word), "problems": g.items })).collect::<Vec<_>>(),
    });
    let command = format!("cargo run --release -p apex-track-editor -- report {}", apex_evidence::shell_join(args));
    let seconds = (started.elapsed().as_secs_f64() * 10.0).round() / 10.0;
    let report = Report::new("track-editor report", command, started_utc, seconds, config, Provenance::collect("main"), checks_out);
    let write = |name: &str, text: &str| {
        let p = dir.join(name);
        std::fs::write(&p, text).map_err(|err| format!("{}: {err}", p.display()))
    };
    write("result.json", &report.to_json())?;
    write("coverage.txt", &coverage)?;
    let origin = b.origin();
    let corner = |s: f64| b.corner_at(s).map(|n| n.name.as_str());
    let listing: String = items.iter().map(|i| item_line(i, origin, corner(i.s_from)) + "\n").collect();
    write("report.txt", &format!("{}\nproblems\n{listing}\ncoverage, every {every:.0} m\n{coverage}", report.render()))?;
    print_summary(&report, &items, &specs, &mask, &b, &dir, server);
    let code = report.status.exit_code();
    if code != 0 {
        std::process::exit(i32::from(code));
    }
    Ok(())
}

fn print_summary(report: &Report, items: &[Item], specs: &[Spec], mask: &[bool], b: &Built, dir: &Path, server: &Server) {
    let origin = b.origin();
    let corner = |s: f64| b.corner_at(s).map(|n| n.name.as_str());
    outln!("{}: {} ({} checks: {} pass, {} fail, {} need review; {} problems)", report.tool, report.status.word(), report.checks.len(), report.count(Status::Pass), report.count(Status::Fail), report.count(Status::NeedsReview), items.len());
    let w = report.checks.iter().map(|c| c.id.len()).max().unwrap_or(0);
    for (c, s) in report.checks.iter().zip(specs) {
        let n = items.iter().filter(|i| i.check == s.id).count();
        outln!("  {:<w$}  {:<12} {:>4} problems over {}", c.id, c.status.word(), n, covered_words(&s.covered, mask));
    }
    let fails: Vec<&Item> = items.iter().filter(|i| i.severity == Severity::Fail).collect();
    let warns = items.iter().filter(|i| i.severity == Severity::Warn).count();
    if !fails.is_empty() {
        outln!("fail ({} warn and the info in report.txt):", warns);
        for i in fails.iter().take(SHOWN) {
            outln!("{}", item_line(i, origin, corner(i.s_from)));
        }
        if fails.len() > SHOWN {
            outln!("  ... {} more in report.txt", fails.len() - SHOWN);
        }
    }
    outln!("{}: result.json (cargo xtask report {}), report.txt, coverage.txt, map.png, at/ (pictures)", server.ws.rel(dir), server.ws.rel(dir));
    outln!("each problem's rerun command is in result.json (details.problems[].rerun) and under its check in report.txt");
}

#[cfg(test)]
mod tests {
    use super::*;

    fn item(id: &str, check: &str, sev: Severity, s: f64, s_to: f64) -> Item {
        Item { id: id.into(), check: check.into(), severity: sev, s_from: s, s_to, side: None, at: [0.0, 0.0], value: 1.0, limit: None, message: String::new(), picture: None }
    }

    #[test]
    fn ranges_wrap_across_the_line() {
        let r = Range { from: 4200.0, to: 50.0, length: 4259.0 };
        assert!(r.holds(4250.0) && r.holds(10.0) && !r.holds(100.0));
        assert!(r.meets(40.0, 80.0) && r.meets(4000.0, 4210.0) && !r.meets(100.0, 200.0));
        let inside = Range { from: 100.0, to: 200.0, length: 4259.0 };
        assert!(inside.meets(50.0, 300.0), "a stretch round the whole range meets it");
    }

    #[test]
    fn a_check_is_picked_by_id_family_or_name() {
        let sel = Selection { checks: vec!["line".into(), "grid_slot".into(), "geometry.crack".into()] };
        assert!(sel.wants("line.line_kink") && sel.wants("placement.grid_slot") && sel.wants("geometry.crack"));
        assert!(!sel.wants("geometry.island") && !sel.wants("placement.pit_box"));
        assert!(sel.wants_family("geometry", ["geometry.crack".to_string()]));
        assert!(!sel.wants_family("findings", ["findings.width_jump".to_string()]));
        assert!(Selection::default().wants("anything.at_all"));
    }

    #[test]
    fn problems_are_numbered_along_the_lap() {
        let mut items = vec![item("", "b.x", Severity::Fail, 300.0, 310.0), item("", "a.y", Severity::Info, 10.0, 12.0), item("", "a.x", Severity::Warn, 10.0, 11.0)];
        number(&mut items);
        let got: Vec<(&str, &str)> = items.iter().map(|i| (i.id.as_str(), i.check.as_str())).collect();
        assert_eq!(got, [("p1", "a.x"), ("p2", "a.y"), ("p3", "b.x")]);
    }

    #[test]
    fn segments_say_what_covered_them_and_the_worst_there() {
        let stations: Vec<f64> = (0..300).map(f64::from).collect();
        let spec = |id: &str, covered: Vec<bool>| Spec { id: id.into(), what: String::new(), unit: "", source: String::new(), covered, skipped: None, note: None };
        let specs = [spec("a.all", vec![true; 300]), spec("b.start", (0..300).map(|i| i < 50).collect())];
        let items = [item("p1", "a.all", Severity::Warn, 120.0, 130.0), item("p2", "a.all", Severity::Fail, 190.0, 215.0)];
        let segs = segments(&specs, &items, &stations, 300.0, 100.0, None);
        assert_eq!(segs.len(), 3);
        assert_eq!((segs[0].checked, segs[0].worst), (2, None));
        assert_eq!((segs[1].checked, segs[1].worst, segs[1].items.clone()), (1, Some(Severity::Fail), vec!["p1".to_string(), "p2".to_string()]));
        assert_eq!((segs[2].worst, segs[2].items.clone()), (Some(Severity::Fail), vec!["p2".to_string()]));
        let only = segments(&specs, &items, &stations, 300.0, 100.0, Some(&Range { from: 250.0, to: 260.0, length: 300.0 }));
        assert_eq!(only.len(), 1);
        assert_eq!(only[0].from, 200.0);
    }

    #[test]
    fn rerun_commands_name_the_check_and_the_stretch() {
        let cmd = Command { track: "zandvoort".into(), build: Build::Preview };
        assert_eq!(cmd.check("line.line_kink"), "cargo run --release -p apex-track-editor -- report zandvoort --build preview --check line.line_kink");
        assert_eq!(cmd.stretch("geometry.crack", 110.4, 230.6), "cargo run --release -p apex-track-editor -- report zandvoort --build preview --check geometry.crack --from 110 --to 231");
    }
}
