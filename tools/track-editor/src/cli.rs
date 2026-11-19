//! The command line: what an agent uses to see the map Jacob sees, read
//! and answer his notes, and preview its edits (see `main.rs` for usage).

use crate::api::{Entry, Server, place_note};
use crate::geometry::{self, Built};
use crate::jobs::{Status as JobStatus, Target};
use crate::notes::{Notes, Status};
use crate::render::{self, MAX_PX, Overlay, Scene};
use crate::tiles::{Layer, Sources, View};
use crate::workspace::Build;
use apex_track_import::edits::{Action, BarrierAction, Edits, GridPoint};
use serde_json::Value;
use std::path::{Path, PathBuf};

pub const USAGE: &str = "usage: track-editor COMMAND ... (run from the repository; docs/TRACK_EDITOR.md)
  serve [--port 8417] [--web DIR]             the editor at http://127.0.0.1:8417 (local only)
  geometry TRACK [--build current|preview]    a build's geometry JSON to stdout
  render TRACK (--at S [--offset D] | --center X,Y | --grid E,N) [--size METRES] [--px N]
      [--layers photo,hillshade,height,asphalt,slope,heightmap]
      [--overlays track,kerbs,runoff,barriers,buildings,pit,edits,notes,grid]
      [--build current|preview] [--compare] OUT.png      a picture of the map, as the browser draws it
  notes TRACK [--all]                         the notes not resolved, with a picture of each
  note TRACK add (--at E,N | --s S) \"text\" [--author A] [--title T]
  note TRACK reply NID \"text\" [--author agent] [--edits e1,e2] [--status open|answered|resolved]
  note TRACK resolve NID | note TRACK reopen NID
  edits TRACK                                 the edits file, one line an edit
  preview TRACK [--no-edits]                  a preview build, its summary, before/after pictures
  lap TRACK [--build current|preview] [--laps N]   robot laps (drive lap, headless)
  sheet TRACK [--every 100] [--size 90] [--from S --to S] [--build current|preview] [--compare]
      [--layers ...] [--overlays ...]          a crop every N m along the lap, 3 x 3 contact sheets, index.txt
  findings TRACK [--build current|preview] [--json]   suspicious places to look at (APE-412)
  help                                        this text";

/// The commands `run` takes (`serve` is main's).
pub const COMMANDS: [&str; 7] = ["geometry", "render", "notes", "note", "edits", "preview", "lap"];

/// Flags and positional arguments, in order.
struct Args {
    flags: Vec<(String, Option<String>)>,
    positional: Vec<String>,
}

/// Flags that take no value.
const SWITCHES: [&str; 4] = ["--compare", "--all", "--no-edits", "--help"];

impl Args {
    fn parse(a: &[String]) -> Result<Self, String> {
        let (mut flags, mut positional) = (Vec::new(), Vec::new());
        let mut it = a.iter();
        while let Some(x) = it.next() {
            if x.starts_with("--") {
                if SWITCHES.contains(&x.as_str()) {
                    flags.push((x.clone(), None));
                } else {
                    flags.push((x.clone(), Some(it.next().ok_or(format!("{x} needs a value"))?.clone())));
                }
            } else {
                positional.push(x.clone());
            }
        }
        Ok(Self { flags, positional })
    }

    fn get(&self, k: &str) -> Option<&str> {
        self.flags.iter().find(|f| f.0 == k).and_then(|f| f.1.as_deref())
    }

    fn has(&self, k: &str) -> bool {
        self.flags.iter().any(|f| f.0 == k)
    }

    fn num(&self, k: &str) -> Result<Option<f64>, String> {
        self.get(k).map(|v| v.parse::<f64>().map_err(|_| format!("{k} {v:?}: a number"))).transpose()
    }

    fn pair(&self, k: &str) -> Result<Option<[f64; 2]>, String> {
        self.get(k)
            .map(|v| {
                let (a, b) = v.split_once(',').ok_or(format!("{k} {v:?}: two numbers, A,B"))?;
                Ok([a.trim().parse().map_err(|_| format!("{k} {v:?}: two numbers"))?, b.trim().parse().map_err(|_| format!("{k} {v:?}: two numbers"))?])
            })
            .transpose()
    }

    /// Only these flags allowed.
    fn only(&self, allowed: &[&str]) -> Result<(), String> {
        match self.flags.iter().find(|f| !allowed.contains(&f.0.as_str())) {
            Some(f) => Err(format!("{}: not an option here\n{USAGE}", f.0)),
            None => Ok(()),
        }
    }
}

pub fn run(server: Server, all: &[String]) -> Result<(), String> {
    let cmd = all[0].as_str();
    if !COMMANDS.contains(&cmd) {
        return Err(format!("unknown command {cmd:?}\n{USAGE}"));
    }
    let a = Args::parse(&all[1..])?;
    if a.has("--help") {
        println!("{USAGE}");
        return Ok(());
    }
    let id = a.positional.first().ok_or_else(|| format!("{cmd} needs a track (track-editor serve lists them at /api/tracks)\n{USAGE}"))?.clone();
    let e = server.entry(&id).map_err(|_| format!("no track {id:?} (track-editor serve lists them at /api/tracks)"))?;
    match cmd {
        "geometry" => {
            a.only(&["--build"])?;
            println!("{}", geometry::geometry(&server.ws, &e.info, Build::parse(a.get("--build"))?)?);
            Ok(())
        }
        "render" => render_cmd(&server, &e, &a),
        "notes" => notes_cmd(&server, &e, &a),
        "note" => note_cmd(&server, &e, &a),
        "edits" => edits_cmd(&server, &e, &a),
        "preview" => preview_cmd(&server, &e, &a),
        "lap" => lap_cmd(&server, &e, &a),
        other => Err(format!("unknown command {other:?}\n{USAGE}")),
    }
}

/// Where a picture is centred.
#[derive(Debug, Clone, Copy)]
enum Centre {
    /// Lap distance and offset to the left [m].
    At(f64, f64),
    /// A track frame point.
    Frame([f64; 2]),
    /// A source grid point.
    Grid([f64; 2]),
}

/// What to draw and how big.
struct Pic {
    centre: Centre,
    size: f64,
    px: usize,
    layers: Vec<Layer>,
    overlays: Vec<Overlay>,
}

/// Draw a picture of `main` (with `compare`'s edges dashed) to `out`; the
/// view it drew.
fn picture(server: &Server, e: &Entry, main: &Built, compare: Option<&Built>, pic: &Pic, out: &Path) -> Result<View, String> {
    let origin = main.origin();
    let (centre, where_) = match pic.centre {
        Centre::At(s, off) => {
            let q = &main.track.stations()[main.station_at(s)];
            ([q.centre.x + off * q.left.x, q.centre.y + off * q.left.y], format!("S {s:.0}{}", if off != 0.0 { format!(" {off:+.0} M") } else { String::new() }))
        }
        Centre::Frame(p) => (p, format!("X {:.0} Y {:.0}", p[0], p[1])),
        Centre::Grid(g) => ([g[0] - origin[0], g[1] - origin[1]], format!("E {:.0} N {:.0}", g[0], g[1])),
    };
    let px = pic.px.clamp(16, MAX_PX);
    let res = pic.size / px as f64;
    let view = View { origin, x0: centre[0] - 0.5 * pic.size, y1: centre[1] + 0.5 * pic.size, res, w: px, h: px };
    let mut sources = Sources::default();
    for &l in &pic.layers {
        match server.sources(e, l, main.build, origin) {
            Ok(s) => {
                sources.photo = sources.photo.or(s.photo);
                sources.band = sources.band.or(s.band);
                sources.dtm = sources.dtm.or(s.dtm);
                sources.dsm = sources.dsm.or(s.dsm);
                sources.heightmap = sources.heightmap.or(s.heightmap);
            }
            Err(err) => eprintln!("layer {}: {err}", l.name()),
        }
    }
    let edits = server.ws.edits_path(&e.info).and_then(|p| Edits::load(&p).ok());
    let notes = server.ws.notes_path(&e.info).and_then(|p| Notes::load(&p).ok());
    let name = main.names.iter().find(|n| {
        let s = main.track.stations()[main.nearest(centre[0], centre[1])].s;
        let len = main.track.length();
        (s - n.from).rem_euclid(len) <= (n.to - n.from).rem_euclid(len)
    });
    let title = format!("{} {} {}{} {:.0} M", e.info.id, main.build.name(), where_, name.map_or(String::new(), |n| format!(" {}", n.name)), pic.size).to_uppercase();
    let scene = Scene { view, layers: &pic.layers, sources: &sources, overlays: &pic.overlays, main, compare, edits: edits.as_ref(), notes: notes.as_ref(), title };
    let c = render::render(&scene);
    if let Some(dir) = out.parent() {
        std::fs::create_dir_all(dir).map_err(|err| format!("{}: {err}", dir.display()))?;
    }
    std::fs::write(out, crate::tiles::png_rgba(c.w, c.h, &c.rgba)).map_err(|err| format!("{}: {err}", out.display()))?;
    Ok(view)
}

/// How a picture's pixels map onto the source grid (north up, square
/// pixels): what an agent needs to put an edit where it sees something.
fn grid_of_pixels(v: &View) -> String {
    let (e0, n0) = (v.origin[0] + v.x0, v.origin[1] + v.y1);
    let (ec, nc) = (e0 + 0.5 * v.res * v.w as f64, n0 - 0.5 * v.res * v.h as f64);
    format!(
        "centre E {ec:.2} N {nc:.2}, {res:.4} m a pixel, north up: pixel (u, v) from the top left is E = {e0:.2} + (u + 0.5) * {res:.4}, N = {n0:.2} - (v + 0.5) * {res:.4}",
        res = v.res
    )
}

fn list<T>(v: Option<&str>, default: &[T], parse: impl Fn(&str) -> Result<T, String>) -> Result<Vec<T>, String>
where
    T: Clone,
{
    match v {
        None => Ok(default.to_vec()),
        Some("none") => Ok(Vec::new()),
        Some(s) => s.split(',').filter(|x| !x.is_empty()).map(|x| parse(x.trim())).collect(),
    }
}

const DEFAULT_OVERLAYS: [Overlay; 7] = [Overlay::Track, Overlay::Kerbs, Overlay::Runoff, Overlay::Barriers, Overlay::Edits, Overlay::Notes, Overlay::Grid];

fn render_cmd(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    a.only(&["--at", "--offset", "--center", "--centre", "--grid", "--size", "--px", "--layers", "--overlays", "--build", "--compare"])?;
    let out = PathBuf::from(a.positional.get(1).ok_or("render needs OUT.png")?);
    let centre = match (a.num("--at")?, a.pair("--center")?.or(a.pair("--centre")?), a.pair("--grid")?) {
        (Some(s), None, None) => Centre::At(s, a.num("--offset")?.unwrap_or(0.0)),
        (None, Some(p), None) => Centre::Frame(p),
        (None, None, Some(g)) => Centre::Grid(g),
        _ => return Err("render needs one of --at S, --center X,Y (track frame) or --grid E,N (source grid)".into()),
    };
    let default_layer = if e.photo.is_some() { vec![Layer::Photo] } else { vec![Layer::Heightmap] };
    let pic = Pic {
        centre,
        size: a.num("--size")?.unwrap_or(120.0),
        px: a.num("--px")?.map_or(1000, |p| p as usize),
        layers: list(a.get("--layers"), &default_layer, Layer::parse)?,
        overlays: list(a.get("--overlays"), &DEFAULT_OVERLAYS, Overlay::parse)?,
    };
    if !(1.0..=20_000.0).contains(&pic.size) {
        return Err("--size: 1 .. 20000 m".into());
    }
    let compare = a.has("--compare");
    let build = if compare { Build::Preview } else { Build::parse(a.get("--build"))? };
    let main = Built::load(&server.ws, &e.info, build)?;
    let current = if compare { Some(Built::load(&server.ws, &e.info, Build::Current)?) } else { None };
    let view = picture(server, e, &main, current.as_ref(), &pic, &out)?;
    println!("{}", out.display());
    println!("{}", grid_of_pixels(&view));
    Ok(())
}

/// A note's picture: 60 m round it, the photo and the overlays.
fn note_pic(at: [f64; 2]) -> Pic {
    Pic { centre: Centre::Grid(at), size: 60.0, px: 600, layers: vec![Layer::Photo], overlays: DEFAULT_OVERLAYS.to_vec() }
}

fn notes_cmd(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    a.only(&["--all"])?;
    let path = server.ws.notes_path(&e.info).ok_or("the track has no recipe, so no notes")?;
    let notes = Notes::load(&path)?;
    let shown: Vec<_> = notes.notes.iter().filter(|n| a.has("--all") || n.status != Status::Resolved).collect();
    println!("{}: {} notes, {} shown{}", path.display(), notes.notes.len(), shown.len(), if a.has("--all") { "" } else { " (not resolved; --all for every one)" });
    if shown.is_empty() {
        return Ok(());
    }
    let main = Built::load(&server.ws, &e.info, Build::Current).ok();
    let dir = server.ws.editor_dir(&e.info.id).join("notes");
    for n in shown {
        println!("\n{} [{}] {}", n.id, n.status.name(), n.title);
        println!("  at E {:.2} N {:.2}{}", n.at[0], n.at[1], n.s.map_or(String::new(), |s| format!(", s {s:.1} m (when made)")));
        if let Some(b) = &main {
            let o = b.origin();
            let q = &b.track.stations()[b.nearest(n.at[0] - o[0], n.at[1] - o[1])];
            let off = (n.at[0] - o[0] - q.centre.x) * q.left.x + (n.at[1] - o[1] - q.centre.y) * q.left.y;
            println!("  on the current build: s {:.1} m, {:.1} m {} of the centreline", q.s, off.abs(), if off >= 0.0 { "left" } else { "right" });
        }
        for m in &n.thread {
            let edits = if m.edits.is_empty() { String::new() } else { format!(" [edits {}]", m.edits.join(", ")) };
            println!("  {} {}: {}{edits}", m.time, m.author, m.text.replace('\n', "\n    "));
        }
        if let Some(b) = &main {
            let out = dir.join(format!("{}.png", n.id));
            match picture(server, e, b, None, &note_pic(n.at), &out) {
                Ok(v) => println!("  picture: {}\n    {}", out.display(), grid_of_pixels(&v)),
                Err(err) => println!("  picture: {err}"),
            }
        }
    }
    Ok(())
}

fn note_cmd(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    let path = server.ws.notes_path(&e.info).ok_or("the track has no recipe, so no notes")?;
    let sub = a.positional.get(1).map(String::as_str).ok_or(USAGE)?;
    let mut notes = Notes::load(&path)?;
    match sub {
        "add" => {
            a.only(&["--at", "--s", "--author", "--title"])?;
            let text = a.positional.get(2).ok_or("note add needs the text")?;
            let (at, s) = place_note(&server.ws, &e.info, a.pair("--at")?, a.num("--s")?)?;
            let id = notes.add(at, s, text, a.get("--author").unwrap_or("agent"), a.get("--title"))?;
            notes.save(&path)?;
            println!("{id} at E {:.2} N {:.2}{}", at[0], at[1], s.map_or(String::new(), |s| format!(", s {s:.1}")));
        }
        "reply" => {
            a.only(&["--author", "--edits", "--status"])?;
            let nid = a.positional.get(2).ok_or("note reply needs the note's id")?;
            let text = a.positional.get(3).ok_or("note reply needs the text")?;
            let edits: Vec<String> = a.get("--edits").map(|s| s.split(',').map(|x| x.trim().to_string()).filter(|x| !x.is_empty()).collect()).unwrap_or_default();
            let status = a.get("--status").map(Status::parse).transpose()?;
            notes.reply(nid, text, a.get("--author").unwrap_or("agent"), edits, status)?;
            notes.save(&path)?;
            println!("{nid}: {}", notes.get(nid).map_or("", |n| n.status.name()));
        }
        "resolve" | "reopen" => {
            a.only(&[])?;
            let nid = a.positional.get(2).ok_or("which note?")?;
            notes.set_status(nid, if sub == "resolve" { Status::Resolved } else { Status::Open })?;
            notes.save(&path)?;
            println!("{nid}: {}", if sub == "resolve" { "resolved" } else { "open" });
        }
        other => return Err(format!("note {other:?}: add, reply, resolve or reopen\n{USAGE}")),
    }
    Ok(())
}

/// One edit as the command line lists it.
struct Item {
    id: String,
    kind: String,
    side: Option<&'static str>,
    enabled: bool,
    points: Vec<GridPoint>,
    note: Option<String>,
}

fn items(e: &Edits) -> Vec<Item> {
    let mut v = Vec::new();
    let item = |id: &str, kind: String, side, enabled, points: Vec<GridPoint>, note: &Option<String>| Item { id: id.into(), kind, side, enabled, points, note: note.clone() };
    for x in &e.centrelines {
        v.push(item(&x.id, "centreline".into(), None, x.enabled, x.points.clone(), &x.note));
    }
    for x in &e.edges {
        v.push(item(&x.id, "edge".into(), Some(x.side.name()), x.enabled, x.points.clone(), &x.note));
    }
    let act = |a: Action| if a == Action::Set { "set" } else { "delete" };
    for x in &e.kerbs {
        let what = format!("kerb {}{}", act(x.action), x.kind.as_ref().map_or(String::new(), |k| format!(" {k}")));
        v.push(item(&x.id, what, Some(x.side.name()), x.enabled, vec![x.from, x.to], &x.note));
    }
    for x in &e.runoff {
        let what = format!("runoff {}{}", act(x.action), x.surface.as_ref().map_or(String::new(), |k| format!(" {k}")));
        v.push(item(&x.id, what, Some(x.side.name()), x.enabled, vec![x.from, x.to], &x.note));
    }
    for x in &e.barriers {
        let what = if x.action == BarrierAction::Add { format!("barrier add {}", x.kind.as_deref().unwrap_or("")) } else { "barrier delete".into() };
        v.push(item(&x.id, what, None, x.enabled, x.points.clone(), &x.note));
    }
    for x in &e.stands {
        v.push(item(&x.id, format!("stand {}", x.name), None, x.enabled, x.corners.clone(), &x.note));
    }
    v
}

fn edits_cmd(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    a.only(&[])?;
    let path = server.ws.edits_path(&e.info).ok_or("the track has no recipe, so no edits file")?;
    let edits = Edits::load(&path)?;
    println!("{}{}", path.display(), if path.is_file() { "" } else { " (not there yet: no edits)" });
    let main = Built::load(&server.ws, &e.info, Build::Current).ok();
    let s_of = |p: &GridPoint| {
        let b = main.as_ref()?;
        let o = b.origin();
        Some(b.track.stations()[b.nearest(p[0] - o[0], p[1] - o[1])].s)
    };
    if let Some(s) = &edits.start {
        println!("start  at E {:.2} N {:.2}{}", s.at[0], s.at[1], s_of(&s.at).map_or(String::new(), |s| format!(" (s {s:.0} on the current build)")));
    }
    for it in items(&edits) {
        let range = match (it.points.first().and_then(s_of), it.points.last().and_then(s_of)) {
            (Some(a), Some(b)) => format!("s {a:.0}..{b:.0}"),
            _ => "s ?".into(),
        };
        println!(
            "{:<6} {:<22} {:<5} {:<12} {} points{}{}",
            it.id,
            it.kind,
            it.side.unwrap_or("-"),
            range,
            it.points.len(),
            if it.enabled { "" } else { "  (disabled)" },
            it.note.map_or(String::new(), |n| format!("  # {n}"))
        );
    }
    if let Some(p) = &edits.pit_lane {
        println!("pit_lane width {:?}, {} points", p.width, p.points.as_ref().map_or(0, Vec::len));
    }
    Ok(())
}

/// Run a job to the end, printing its output as it comes.
fn follow(server: &Server, id: &str) -> Result<crate::jobs::Job, String> {
    let mut shown = 0;
    loop {
        let j = server.jobs.wait(id, Some(std::time::Duration::from_millis(250))).ok_or("the job went")?;
        for l in &j.log[shown.min(j.log.len())..] {
            println!("  | {l}");
        }
        shown = j.log.len();
        if j.status != JobStatus::Running {
            return Ok(j);
        }
    }
}

fn preview_cmd(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    a.only(&["--no-edits"])?;
    let spec = server.build_spec(&e.info, Target::Preview, !a.has("--no-edits"))?;
    println!("preview build: {}", spec.args.join(" "));
    let job = server.jobs.start(spec, &server.hub)?;
    let job = follow(server, &job.id)?;
    let s = &job.result;
    println!("\npreview build {}{}", if job.status == JobStatus::Ok { "ok" } else { "FAILED" }, job.error.as_ref().map_or(String::new(), |e| format!(": {e}")));
    let current = Built::load(&server.ws, &e.info, Build::Current).ok();
    print_summary(s, current.as_ref());
    if job.status != JobStatus::Ok {
        return Err("the preview build failed".into());
    }
    let preview = Built::load(&server.ws, &e.info, Build::Preview)?;
    let Some(current) = current else { return Ok(()) };
    let edits = server.ws.edits_path(&e.info).map(|p| Edits::load(&p)).transpose()?.unwrap_or_default();
    let dir = server.ws.preview_dir(&e.info.id).join("edits");
    for it in items(&edits).into_iter().filter(|i| i.enabled && !i.points.is_empty()) {
        let (lo, hi) = it.points.iter().fold(([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]), |(lo, hi), p| ([lo[0].min(p[0]), lo[1].min(p[1])], [hi[0].max(p[0]), hi[1].max(p[1])]));
        let size = ((hi[0] - lo[0]).max(hi[1] - lo[1]) + 40.0).clamp(60.0, 400.0);
        let pic = Pic {
            centre: Centre::Grid([0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])]),
            size,
            px: 800,
            layers: vec![if e.photo.is_some() { Layer::Photo } else { Layer::Heightmap }],
            overlays: vec![Overlay::Track, Overlay::Kerbs, Overlay::Runoff, Overlay::Barriers, Overlay::Edits, Overlay::Grid],
        };
        let out = dir.join(format!("{}.png", it.id));
        picture(server, e, &preview, Some(&current), &pic, &out)?;
        println!("{} ({}): {}", it.id, it.kind, out.display());
    }
    Ok(())
}

/// The asphalt width's range over a build [m].
fn width_range(b: &Built) -> [f64; 2] {
    b.track.stations().iter().fold([f64::INFINITY, f64::NEG_INFINITY], |r, q| [r[0].min(2.0 * q.half_width), r[1].max(2.0 * q.half_width)])
}

fn print_summary(s: &Value, current: Option<&Built>) {
    if s.is_null() {
        println!("(no summary written)");
        return;
    }
    if let Some(edits) = s["edits"].as_array() {
        println!("edits: {}", if edits.is_empty() { "none" } else { "" });
        for x in edits {
            println!(
                "  {:<6} {:<10} {:<8} {}",
                x["id"].as_str().unwrap_or("?"),
                x["kind"].as_str().unwrap_or(""),
                x["status"].as_str().unwrap_or(""),
                x["message"].as_str().unwrap_or("")
            );
        }
    }
    if let Some(checks) = s["checks"].as_array() {
        println!("checks:");
        for c in checks {
            println!("  [{}] {}", c["status"].as_str().unwrap_or("?"), c["text"].as_str().unwrap_or(""));
        }
    }
    let before_len = current.map(|b| b.track.length());
    let before_w = current.map(width_range);
    if let Some(len) = s["length"].as_f64() {
        println!("length: {} -> {len:.1} m", before_len.map_or("?".into(), |l| format!("{l:.1}")));
    }
    if let Some(w) = s["width"].as_array() {
        let w: Vec<f64> = w.iter().filter_map(Value::as_f64).collect();
        if w.len() == 2 {
            println!("width: {} -> {:.1} .. {:.1} m", before_w.map_or("?".into(), |b| format!("{:.1} .. {:.1}", b[0], b[1])), w[0], w[1]);
        }
    }
    if let Some(err) = s["error"].as_str() {
        println!("error: {err}");
    }
}

fn lap_cmd(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    a.only(&["--build", "--laps"])?;
    let build = Build::parse(a.get("--build"))?;
    let laps = a.num("--laps")?.unwrap_or(1.0) as u32;
    let spec = server.lap_spec(&e.info, build, laps)?;
    println!("drive {}", spec.args.join(" "));
    let job = server.jobs.start(spec, &server.hub)?;
    let job = follow(server, &job.id)?;
    let r = &job.result;
    for l in r["laps"].as_array().into_iter().flatten() {
        println!("lap {}: {}", l["lap"], l["time"].as_str().unwrap_or("?"));
    }
    for o in r["offs"].as_array().into_iter().flatten() {
        println!("off (track limits) on lap {} at s {} m", o["lap"], o["s"]);
    }
    if job.status != JobStatus::Ok {
        return Err(job.error.unwrap_or_else(|| "drive lap failed".into()));
    }
    Ok(())
}
