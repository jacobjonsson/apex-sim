use crate::api::{Entry, Server, place_note};
use crate::geometry::{self, Built};
use crate::jobs::{self, Status as JobStatus, Target};
use crate::strip;
use crate::notes::{Notes, Status};
use crate::render::{self, MAX_PX, Overlay, Scene};
use crate::tiles::{Layer, Sources, View};
use crate::workspace::Build;
use apex_track_import::edits::{Action, BarrierAction, Edits, GridPoint, Replace};
use serde_json::Value;
use std::path::{Path, PathBuf};

pub const USAGE: &str = "usage: track-editor COMMAND ... (run from the repository; docs/TRACK_EDITOR.md)
  serve [--port 8417] [--web DIR]             the editor at http://127.0.0.1:8417 (local only)
  build TRACK [--apply] [--out DIR] [--far] [--no-edits | --edits FILE] [--summary FILE]
                                              build a track from its recipe: a preview into
                                              out/track-editor/<id>/preview/ (or DIR; --far: its far land too); --apply into data/
                                              with the far land and the library entry (only with Jacob's OK)
  fetch TRACK [--dry-run] [--force] [--far] [--yes]   download a recipe's inputs (only with Jacob's OK;
                                              --dry-run lists them)
  new search QUERY | new raceways --bbox S,W,N,E | new sources --at LAT,LON
  new recipe ID --name N --layout L --country CC --bbox S,W,N,E --terrain SOURCE (--ways IDS | --start-node N) ...
                                              a new circuit from the command line: the wizard's steps
                                              (track-editor new help)
  geometry TRACK [--build current|preview]    a build's geometry JSON to stdout
  at TRACK S [--offset D] [--build current|preview]   lap distance -> grid E,N, edges, kerbs
  where TRACK E,N [--build current|preview]   grid point -> s, offset, edges, corner
  kerbs TRACK [--build current|preview] [--from S --to S]   the kerb list, the straightened strip (cropped)
  section TRACK S [--build current|preview] [--half 20] [--png OUT]   the cross-section as text (every 0.5 m), a chart
  trace TRACK --side left|right --from S --to S (--line [--line-side inner|middle|outer] | --face | --edge)
      [--every 2] [--window 4] [--bridge 10] [--build current|preview] [--against ID]
      [--write ID [--note \"...\"]] [--edits FILE]   an edge traced from the photo or LiDAR, as grid points
  render TRACK (--at S [--offset D] | --s S[:OFFSET] | --center X,Y | --grid E,N) [--size METRES] [--px N]
      [--layers photo,hillshade,height,asphalt,slope,heightmap]
      [--overlays track,kerbs,runoff,barriers,buildings,pit,edits,notes,grid]
      [--build current|preview] [--compare] OUT.png      a picture of the map, as the browser draws it
  notes TRACK [--all]                         the notes not resolved, with a picture of each
  note TRACK add (--at E,N | --s S[:OFFSET]) \"text\" [--author A] [--title T]
  note TRACK reply NID \"text\" [--author agent] [--edits e1,e2] [--pictures out/a.png,...] [--status open|answered|resolved]
  note TRACK resolve NID | note TRACK reopen NID | note TRACK hold NID | note TRACK release NID
  edits TRACK                                 the edits file, one line an edit
  profile TRACK [--from S --to S] [--every 10] [--build current|preview] [--against preview|current|TRACK|none]
                                              height (in the terrain's datum), bank and grade along the lap,
                                              against another build at the same grid points
  preview TRACK [--no-edits] [--log]          a preview build (as the browser's Preview), its summary,
                                              before/after pictures
  lap TRACK [--build current|preview] [--laps N]   robot laps (drive lap, headless)
  sheet TRACK [--every 100] [--size 90] [--from S --to S] [--build current|preview] [--compare]
      [--layers ...] [--overlays ...]          a crop every N m along the lap, 3 x 3 contact sheets, index.txt
  findings TRACK [--build current|preview] [--json]   suspicious places to look at (APE-412)
  report TRACK [--build current|preview] [--check ID[,ID]] [--from S --to S] [--pictures N] [--list]
                                              every located check (findings, geometry, placement, boundary,
                                              terrain edge, barriers, racing line) as one verification result
                                              with a map, pictures, coverage and a rerun per problem (APE-343)
  validate TRACK [--build current|preview] [--out FILE.json]   the mesh and surface checks (apex_track::validate):
                                              nonmanifold, inverted, folds, cracks, islands, slivers,
                                              width / bank / grade jumps, render against collision heights,
                                              each with its severity, s and grid E,N (APE-342)
  trace-check TRACK FILE [--build current|preview] [--save] [--json]
                                              a recorded lap (GPX, or CSV with time, lat, lon and optional
                                              height and speed) against the build: lap and sector times beside
                                              the robot's, how far it runs off the asphalt, its height (APE-425);
                                              --save keeps it in out/track-editor/<id>/reference/ for the editor
  trace-check TRACK TRAJECTORY --write-gpx OUT.gpx [--rate 10]   a GPX from a drive trajectory (a synthetic recording)
  watch TRACK [--all] [--once] [--dry-run] [--budget 5] [--timeout 30] [--poll 5] [--command \"PROGRAM ARG ...\"]
                                              work each new open note with an agent (claude -p and the
                                              track-editor skill), one at a time; posts the trail, edit ids
                                              and before/after pictures to the note; never applies (APE-426)
  help                                        this text";

pub const COMMANDS: [&str; 15] = ["trace-check", "validate", "geometry", "render", "notes", "note", "edits", "preview", "lap", "at", "where", "kerbs", "section", "trace", "profile"];

pub struct Args {
    flags: Vec<(String, Option<String>)>,
    pub positional: Vec<String>,
}

const SWITCHES: &[&str] = &[
    "--compare",
    "--all",
    "--no-edits",
    "--log",
    "--help",
    "--line",
    "--face",
    "--edge",
    "--dsm-only",
    "--apply",
    "--dry-run",
    "--force",
    "--far",
    "--yes",
    "--refresh",
    "--json",
    "--despike",
    "--no-pit",
    "--no-far",
    "--replace-far",
    "--overwrite",
    "--list",
    "--save",
];

impl Args {
    pub fn parse(a: &[String]) -> Result<Self, String> {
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

    pub fn get(&self, k: &str) -> Option<&str> {
        self.flags.iter().find(|f| f.0 == k).and_then(|f| f.1.as_deref())
    }

    pub fn has(&self, k: &str) -> bool {
        self.flags.iter().any(|f| f.0 == k)
    }

    pub fn num(&self, k: &str) -> Result<Option<f64>, String> {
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

    fn s_offset(&self, k: &str) -> Result<Option<(f64, f64)>, String> {
        self.get(k).map(|v| parse_s_offset(v).ok_or(format!("{k} {v:?}: S or S:OFFSET, metres (OFFSET left +)"))).transpose()
    }

    pub fn only(&self, allowed: &[&str]) -> Result<(), String> {
        match self.flags.iter().find(|f| !allowed.contains(&f.0.as_str())) {
            Some(f) => Err(format!("{}: not an option here\n{USAGE}", f.0)),
            None => Ok(()),
        }
    }
}

fn parse_s_offset(v: &str) -> Option<(f64, f64)> {
    let (s, off) = v.split_once(':').unwrap_or((v, "0"));
    let (s, off) = (s.trim().parse::<f64>().ok()?, off.trim().parse::<f64>().ok()?);
    (s.is_finite() && off.is_finite()).then_some((s, off))
}

fn parse_grid(v: &str) -> Option<[f64; 2]> {
    let (e, n) = v.split_once(',')?;
    Some([e.trim().parse().ok()?, n.trim().parse().ok()?])
}

pub fn run(server: Server, all: &[String]) -> Result<(), String> {
    let cmd = all[0].as_str();
    if !COMMANDS.contains(&cmd) {
        return Err(format!("unknown command {cmd:?}\n{USAGE}"));
    }
    let a = Args::parse(&all[1..])?;
    if a.has("--help") {
        outln!("{USAGE}");
        return Ok(());
    }
    let id = a.positional.first().ok_or_else(|| format!("{cmd} needs a track (track-editor serve lists them at /api/tracks)\n{USAGE}"))?.clone();
    let e = server.entry(&id).map_err(|_| format!("no track {id:?} (track-editor serve lists them at /api/tracks)"))?;
    match cmd {
        "geometry" => {
            a.only(&["--build"])?;
            outln!("{}", geometry::geometry(&server.ws, &e.info, Build::parse(a.get("--build"))?)?);
            Ok(())
        }
        "validate" => validate_cmd(&server, &e, &a),
        "render" => render_cmd(&server, &e, &a),
        "notes" => notes_cmd(&server, &e, &a),
        "note" => note_cmd(&server, &e, &a),
        "edits" => edits_cmd(&server, &e, &a),
        "preview" => preview_cmd(&server, &e, &a),
        "lap" => lap_cmd(&server, &e, &a),
        "at" => at_cmd(&server, &e, &a),
        "where" => where_cmd(&server, &e, &a),
        "kerbs" => kerbs_cmd(&server, &e, &a),
        "section" => crate::section::cli(&server, &e, &a),
        "trace" => crate::trace::cli(&server, &e, &a),
        "profile" => crate::elevation::profile_cmd(&server, &e, &a),
        "trace-check" => crate::recorded::cli(&server, &e, &a),
        other => Err(format!("unknown command {other:?}\n{USAGE}")),
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) enum Centre {
    At(f64, f64),
    Frame([f64; 2]),
    Grid([f64; 2]),
}

pub(crate) struct Pic {
    pub centre: Centre,
    pub size: f64,
    pub px: usize,
    pub layers: Vec<Layer>,
    pub overlays: Vec<Overlay>,
}

fn picture(server: &Server, e: &Entry, main: &Built, compare: Option<&Built>, pic: &Pic, out: &Path) -> Result<View, String> {
    let (c, view) = canvas(server, e, main, compare, pic)?;
    write_png(&c, out)?;
    Ok(view)
}

pub(crate) fn write_png(c: &crate::draw::Canvas, out: &Path) -> Result<(), String> {
    if let Some(dir) = out.parent() {
        std::fs::create_dir_all(dir).map_err(|err| format!("{}: {err}", dir.display()))?;
    }
    std::fs::write(out, crate::tiles::png_rgba(c.w, c.h, &c.rgba)).map_err(|err| format!("{}: {err}", out.display()))
}

pub(crate) fn canvas(server: &Server, e: &Entry, main: &Built, compare: Option<&Built>, pic: &Pic) -> Result<(crate::draw::Canvas, View), String> {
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
    let name = main.corner_at(main.track.stations()[main.nearest(centre[0], centre[1])].s);
    let title = format!("{} {} {}{} {:.0} M", e.info.id, main.build.name(), where_, name.map_or(String::new(), |n| format!(" {}", n.name)), pic.size).to_uppercase();
    let scene = Scene { view, layers: &pic.layers, sources: &sources, overlays: &pic.overlays, main, compare, edits: edits.as_ref(), notes: notes.as_ref(), title };
    Ok((render::render(&scene), view))
}

pub(crate) fn grid_of_pixels(v: &View) -> String {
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

pub(crate) const DEFAULT_OVERLAYS: [Overlay; 7] = [Overlay::Track, Overlay::Kerbs, Overlay::Runoff, Overlay::Barriers, Overlay::Edits, Overlay::Notes, Overlay::Grid];

fn render_cmd(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    a.only(&["--at", "--s", "--offset", "--center", "--centre", "--grid", "--size", "--px", "--layers", "--overlays", "--build", "--compare"])?;
    let out = PathBuf::from(a.positional.get(1).ok_or("render needs OUT.png")?);
    let at = match (a.num("--at")?, a.s_offset("--s")?) {
        (Some(s), None) => Some((s, a.num("--offset")?.unwrap_or(0.0))),
        (None, at) => at,
        (Some(_), Some(_)) => return Err("render: --at or --s, not both".into()),
    };
    let centre = match (at, a.pair("--center")?.or(a.pair("--centre")?), a.pair("--grid")?) {
        (Some((s, off)), None, None) => Centre::At(s, off),
        (None, Some(p), None) => Centre::Frame(p),
        (None, None, Some(g)) => Centre::Grid(g),
        _ => return Err("render needs one of --at S [--offset D], --s S[:OFFSET], --center X,Y (track frame) or --grid E,N (source grid)".into()),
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
    outln!("{}", server.ws.rel(&out));
    outln!("{}", grid_of_pixels(&view));
    Ok(())
}

fn note_pic(at: [f64; 2]) -> Pic {
    Pic { centre: Centre::Grid(at), size: 60.0, px: 600, layers: vec![Layer::Photo], overlays: DEFAULT_OVERLAYS.to_vec() }
}

fn notes_cmd(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    a.only(&["--all"])?;
    let path = server.ws.notes_path(&e.info).ok_or("the track has no recipe, so no notes")?;
    let notes = Notes::load(&path)?;
    let shown: Vec<_> = notes.notes.iter().filter(|n| a.has("--all") || n.status != Status::Resolved).collect();
    outln!("{}: {} notes, {} shown{}", server.ws.rel(&path), notes.notes.len(), shown.len(), if a.has("--all") { "" } else { " (not resolved; --all for every one)" });
    if shown.is_empty() {
        return Ok(());
    }
    let main = Built::load(&server.ws, &e.info, Build::Current).ok();
    let dir = server.ws.editor_dir(&e.info.id).join("notes");
    for n in shown {
        outln!("\n{} [{}{}] {}", n.id, n.status.name(), if n.hold { ", held" } else { "" }, n.title);
        outln!("  at E {:.2} N {:.2}{}", n.at[0], n.at[1], n.s.map_or(String::new(), |s| format!(", s {s:.1} m (when made)")));
        if let Some(b) = &main {
            let o = b.origin();
            let q = &b.track.stations()[b.nearest(n.at[0] - o[0], n.at[1] - o[1])];
            let off = (n.at[0] - o[0] - q.centre.x) * q.left.x + (n.at[1] - o[1] - q.centre.y) * q.left.y;
            outln!("  on the current build: s {:.1} m, {:.1} m {} of the centreline", q.s, off.abs(), if off >= 0.0 { "left" } else { "right" });
        }
        for m in &n.thread {
            let edits = if m.edits.is_empty() { String::new() } else { format!(" [edits {}]", m.edits.join(", ")) };
            let pictures = if m.pictures.is_empty() { String::new() } else { format!(" [pictures {}]", m.pictures.join(", ")) };
            outln!("  {} {}: {}{edits}{pictures}", m.time, m.author, m.text.replace('\n', "\n    "));
        }
        if let Some(b) = &main {
            let out = dir.join(format!("{}.png", n.id));
            match picture(server, e, b, None, &note_pic(n.at), &out) {
                Ok(v) => outln!("  picture: {}\n    {}", server.ws.rel(&out), grid_of_pixels(&v)),
                Err(err) => outln!("  picture: {err}"),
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
            let (at, s) = match (a.pair("--at")?, a.s_offset("--s")?) {
                (None, Some((s, off))) if off != 0.0 => {
                    let b = Built::load(&server.ws, &e.info, Build::Current)?;
                    let f = b.frame.ok_or("the current build has no frame on the grid")?;
                    let p = geometry::place_at(b.track.stations(), b.track.length(), s, off);
                    (f.grid_point(p.x, p.y), Some(s))
                }
                (at, s) => place_note(&server.ws, &e.info, at, s.map(|x| x.0))?,
            };
            let id = notes.add(at, s, text, a.get("--author").unwrap_or("agent"), a.get("--title"))?;
            notes.save(&path)?;
            outln!("{id} at E {:.2} N {:.2}{}", at[0], at[1], s.map_or(String::new(), |s| format!(", s {s:.1}")));
        }
        "reply" => {
            a.only(&["--author", "--edits", "--status", "--pictures"])?;
            let nid = a.positional.get(2).ok_or("note reply needs the note's id")?;
            let text = a.positional.get(3).ok_or("note reply needs the text")?;
            let list = |k: &str| -> Vec<String> { a.get(k).map(|s| s.split(',').map(|x| x.trim().replace('\\', "/")).filter(|x| !x.is_empty()).collect()).unwrap_or_default() };
            let status = a.get("--status").map(Status::parse).transpose()?;
            let author = a.get("--author").unwrap_or("agent").to_string();
            notes.post(nid, crate::notes::Message { author, time: crate::util::now_iso(), text: text.clone(), edits: list("--edits"), pictures: list("--pictures") }, status)?;
            notes.save(&path)?;
            outln!("{nid}: {}", notes.get(nid).map_or("", |n| n.status.name()));
        }
        "resolve" | "reopen" => {
            a.only(&[])?;
            let nid = a.positional.get(2).ok_or("which note?")?;
            notes.set_status(nid, if sub == "resolve" { Status::Resolved } else { Status::Open })?;
            notes.save(&path)?;
            outln!("{nid}: {}", if sub == "resolve" { "resolved" } else { "open" });
        }
        "hold" | "release" => {
            a.only(&[])?;
            let nid = a.positional.get(2).ok_or("which note?")?;
            notes.set_hold(nid, sub == "hold")?;
            notes.save(&path)?;
            outln!("{nid}: {}", if sub == "hold" { "held: track-editor watch leaves it" } else { "released: track-editor watch may take it" });
        }
        other => return Err(format!("note {other:?}: add, reply, resolve, reopen, hold or release\n{USAGE}")),
    }
    Ok(())
}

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
        let whole = if x.replace == Some(Replace::Whole) { " whole" } else { "" };
        let what = format!("kerb {}{}{whole}", act(x.action), x.kind.as_ref().map_or(String::new(), |k| format!(" {k}")));
        v.push(item(&x.id, what, Some(x.side.name()), x.enabled, vec![x.from, x.to], &x.note));
    }
    for x in &e.runoff {
        let whole = if x.replace == Some(Replace::Whole) { " whole" } else { "" };
        let what = format!("runoff {}{}{whole}", act(x.action), x.surface.as_ref().map_or(String::new(), |k| format!(" {k}")));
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
    outln!("{}{}", server.ws.rel(&path), if path.is_file() { "" } else { " (not there yet: no edits)" });
    let main = Built::load(&server.ws, &e.info, Build::Current).ok();
    let s_of = |p: &GridPoint| {
        let b = main.as_ref()?;
        let o = b.origin();
        Some(b.track.stations()[b.nearest(p[0] - o[0], p[1] - o[1])].s)
    };
    if let Some(s) = &edits.start {
        outln!("start  at E {:.2} N {:.2}{}", s.at[0], s.at[1], s_of(&s.at).map_or(String::new(), |s| format!(" (s {s:.0} on the current build)")));
    }
    for it in items(&edits) {
        let range = match (it.points.first().and_then(s_of), it.points.last().and_then(s_of)) {
            (Some(a), Some(b)) => format!("s {a:.0}..{b:.0}"),
            _ => "s ?".into(),
        };
        outln!(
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
    for x in &edits.elevations {
        outln!("{}", crate::elevation::edit_line(x, main.as_ref()));
    }
    if let Some(p) = &edits.pit_lane {
        outln!("pit_lane width {:?}, {} points, inner line {} points", p.width, p.points.as_ref().map_or(0, Vec::len), p.inner.as_ref().map_or(0, Vec::len));
    }
    let names = main.as_ref().and_then(|b| Some(geometry::edit_names(&edits.corners, &b.track, b.frame?))).unwrap_or_default();
    for (k, c) in edits.corners.iter().enumerate() {
        let range = names.get(k).map_or("s ?".to_string(), |n| format!("s {:.0}..{:.0}", n.from, n.to));
        outln!("corner {:<22} {range}{}", c.name, c.note.as_ref().map_or(String::new(), |n| format!("  # {n}")));
    }
    Ok(())
}

fn follow(server: &Server, id: &str, show: impl Fn(&str) -> bool) -> Result<crate::jobs::Job, String> {
    let mut shown = 0;
    loop {
        let j = server.jobs.wait(id, Some(std::time::Duration::from_millis(250))).ok_or("the job went")?;
        for l in j.log[shown.min(j.log.len())..].iter().filter(|l| show(l)) {
            outln!("  | {l}");
        }
        shown = j.log.len();
        if j.status != JobStatus::Running {
            return Ok(j);
        }
    }
}

pub fn matters(line: &str) -> bool {
    let l = line.to_lowercase();
    !l.contains("[ok]")
        && ["warn", "fail", "error", "capped", "edit ", "edits (", "edge", "coverage", "kerbs from", "run-off from", "loaded:"].iter().any(|k| l.contains(k))
}

fn preview_cmd(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    a.only(&["--no-edits", "--log"])?;
    let spec = server.build_spec(&e.info, Target::Preview, !a.has("--no-edits"))?;
    outln!("preview build: {} {}", apex_track_import::slashed(&spec.program), spec.args.join(" "));
    let whole = a.has("--log");
    if !whole {
        outln!("(the lines that matter: warnings, failures, capped widths, edits, edge coverage; --log for every line)");
    }
    let job = server.jobs.start(spec, &server.hub)?;
    let job = follow(server, &job.id, |l| whole || matters(l))?;
    let s = &job.result;
    outln!("\npreview build {}{}", if job.status == JobStatus::Ok { "ok" } else { "FAILED" }, job.error.as_ref().map_or(String::new(), |e| format!(": {e}")));
    let current = Built::load(&server.ws, &e.info, Build::Current).ok();
    print_summary(s, current.as_ref());
    let report = server.ws.diagnostics_dir(&e.info, Build::Preview).join("report.txt");
    if report.is_file() {
        outln!("report and checklist: {}", server.ws.rel(&report));
    }
    if job.status != JobStatus::Ok {
        return Err("the preview build failed".into());
    }
    let preview = Built::load(&server.ws, &e.info, Build::Preview)?;
    let Some(current) = current else { return Ok(()) };
    let edits = server.ws.edits_path(&e.info).map(|p| Edits::load(&p)).transpose()?.unwrap_or_default();
    let shifts: Vec<_> = edits.edges.iter().filter(|x| x.enabled).map(|x| (x, crate::trace::edge_shift(&current, &preview, x))).collect();
    if !shifts.is_empty() {
        outln!("\nedge edits before -> after, on the current build's station centres (each the edge's distance from the edit's line along that station's cross-section):");
        for (x, sh) in shifts {
            match sh {
                Some(sh) => outln!(
                    "  {:<6} {:<5} {} stations s {:.0}..{:.0}: off the edit's line {:.2} -> {:.2} m mean, {:.2} -> {:.2} m at the most; the edge moved {:+.2} m mean ({:+.2} m at the most, + outward)",
                    x.id,
                    x.side.name(),
                    sh.stations,
                    sh.s[0],
                    sh.s[1],
                    sh.before[0],
                    sh.after[0],
                    sh.before[1],
                    sh.after[1],
                    sh.moved[0],
                    sh.moved[1]
                ),
                None => outln!("  {:<6} {:<5} no station of the current build meets its line", x.id, x.side.name()),
            }
        }
    }
    let lines = crate::elevation::preview_lines(&edits, &current, &preview);
    if !lines.is_empty() {
        outln!("\nelevation edits before -> after (current -> preview at the same grid points; heights in the terrain's datum):");
        for l in lines {
            outln!("{l}");
        }
    }
    let dir = server.ws.preview_dir(&e.info.id).join("edits");
    if let Ok(rd) = std::fs::read_dir(&dir) {
        for f in rd.flatten().filter(|f| f.path().extension().is_some_and(|x| x == "png")) {
            let _ = std::fs::remove_file(f.path());
        }
    }
    let mut tiles = Vec::new();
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
        outln!("{} ({}): {}", it.id, it.kind, server.ws.rel(&out));
        if let Ok(c) = std::fs::read(&out).map_err(|e| e.to_string()).and_then(|b| strip::read_png(&b)) {
            tiles.push((format!("{} {} {:.0} m", it.id, it.kind, size), c));
        }
    }
    if !tiles.is_empty() {
        let all = dir.join("all.png");
        strip::write_png(&all, &strip::contact_sheet(&tiles, MAX_PX))?;
        outln!("all {} edits on one sheet (the preview's edges solid, the current build's dashed): {}", tiles.len(), server.ws.rel(&all));
    }
    Ok(())
}

fn width_range(b: &Built) -> [f64; 2] {
    b.track.stations().iter().fold([f64::INFINITY, f64::NEG_INFINITY], |r, q| [r[0].min(2.0 * q.half_width), r[1].max(2.0 * q.half_width)])
}

fn print_summary(s: &Value, current: Option<&Built>) {
    if s.is_null() {
        outln!("(no summary written)");
        return;
    }
    if let Some(edits) = s["edits"].as_array() {
        outln!("edits: {}", if edits.is_empty() { "none" } else { "" });
        let w = edits.iter().filter_map(|x| x["id"].as_str()).map(|s| s.chars().count()).max().unwrap_or(6).max(6);
        for x in edits {
            outln!(
                "  {:<w$} {:<7} {:<8} {}",
                x["id"].as_str().unwrap_or("?"),
                x["kind"].as_str().unwrap_or(""),
                x["status"].as_str().unwrap_or(""),
                x["message"].as_str().unwrap_or("")
            );
        }
    }
    if let Some(checks) = s["checks"].as_array() {
        outln!("checklist:");
        for c in checks {
            outln!("  [{}] {}", c["status"].as_str().unwrap_or("?"), c["text"].as_str().unwrap_or(""));
        }
    }
    let before_len = current.map(|b| b.track.length());
    let before_w = current.map(width_range);
    if let Some(len) = s["length"].as_f64() {
        outln!("length: {} -> {len:.1} m", before_len.map_or("?".into(), |l| format!("{l:.1}")));
    }
    if let Some(w) = s["width"].as_array() {
        let w: Vec<f64> = w.iter().filter_map(Value::as_f64).collect();
        if w.len() == 2 {
            outln!("width: {} -> {:.1} .. {:.1} m", before_w.map_or("?".into(), |b| format!("{:.1} .. {:.1}", b[0], b[1])), w[0], w[1]);
        }
    }
    if let Some(err) = s["error"].as_str() {
        outln!("error: {err}");
    }
}

fn lap_cmd(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    a.only(&["--build", "--laps"])?;
    let build = Build::parse(a.get("--build"))?;
    let laps = a.num("--laps")?.unwrap_or(1.0) as u32;
    let mut spec = server.lap_spec(&e.info, build, laps)?;
    if jobs::find_drive(server.exe_dir.as_deref()).is_none() {
        let args = jobs::drive_build_command();
        outln!("no drive executable beside track-editor or in the target folder's release or fast-release: building it once: cargo {}", args.join(" "));
        let ok = std::process::Command::new("cargo").args(&args).current_dir(server.ws.root()).status().map_err(|e| format!("cargo: {e}"))?;
        if !ok.success() {
            return Err(format!("cargo {} failed", args.join(" ")));
        }
        spec = server.lap_spec(&e.info, build, laps)?;
    }
    outln!("running: {} {}", apex_track_import::slashed(&spec.program), spec.args.join(" "));
    let job = server.jobs.start(spec, &server.hub)?;
    let job = follow(server, &job.id, |_| true)?;
    let r = &job.result;
    for l in r["laps"].as_array().into_iter().flatten() {
        outln!("lap {}: {}", l["lap"], l["time"].as_str().unwrap_or("?"));
    }
    for o in r["offs"].as_array().into_iter().flatten() {
        outln!("off (track limits) on lap {} at s {} m", o["lap"], o["s"]);
    }
    if job.status != JobStatus::Ok {
        return Err(job.error.unwrap_or_else(|| "drive lap failed".into()));
    }
    Ok(())
}

fn side_text(b: &Built, i: usize, side: usize) -> String {
    let kerb = match b.track.kerb_kinds()[i][side] {
        Some(k) => format!("kerb {} {:.2} m", k.name(), b.track.kerb_strip(i)[side]),
        None => format!("no kerb (grass strip {:.2} m)", b.track.kerb_strip(i)[side]),
    };
    let runoff = match b.track.runoff_at(i)[side] {
        Some(r) => format!("run-off {} {:.0} m", if r.material == apex_track::Material::Gravel { "gravel" } else { "paved" }, r.depth),
        None => "no run-off (grass verge)".to_string(),
    };
    format!("{kerb}, {runoff}")
}

fn at_cmd(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    a.only(&["--offset", "--build"])?;
    let v = a.positional.get(1).ok_or("at needs a lap distance: at TRACK S [--offset D] (or S:OFFSET)")?;
    let (s, off) = parse_s_offset(v).ok_or(format!("{v:?}: a lap distance S or S:OFFSET [m]"))?;
    let off = a.num("--offset")?.unwrap_or(off);
    let b = Built::load(&server.ws, &e.info, Build::parse(a.get("--build"))?)?;
    let (st, len) = (b.track.stations(), b.track.length());
    let p = geometry::place_at(st, len, s, off);
    let g = b.origin();
    outln!("{} {} build ({len:.1} m lap, {} stations): s {:.1} m, {:.2} m {} of the centreline", e.info.id, b.build.name(), st.len(), p.s, off.abs(), if off >= 0.0 { "left" } else { "right" });
    outln!("  grid   E {:.2} N {:.2}{}", g[0] + p.x, g[1] + p.y, if b.frame.is_none() { " (no frame on the grid: the track frame)" } else { "" });
    outln!("  track  x {:.2} y {:.2}", p.x, p.y);
    outln!("  corner {}", b.corner_at(p.s).map_or("-", |n| n.name.as_str()));
    let i = p.station;
    outln!("  station {i} (s {:.1}): asphalt {:.2} m wide (half {:.2} m)", st[i].s, 2.0 * p.half, p.half);
    let h = crate::elevation::at_s(&b, s);
    outln!(
        "  height {:.3} m{} (z {:.3} in the track frame), bank {:+.2} deg (left edge up +), grade {:+.2} %",
        h.z,
        b.frame.map_or(String::new(), |_| " in the terrain's datum".to_string()),
        h.z - b.frame.map_or(0.0, |f| f.origin[2]),
        h.bank,
        h.grade
    );
    outln!("    left:  {}", side_text(&b, i, 1));
    outln!("    right: {}", side_text(&b, i, 0));
    let l = geometry::place_at(st, len, s, p.half);
    let r = geometry::place_at(st, len, s, -p.half);
    outln!("  left edge   E {:.2} N {:.2}", g[0] + l.x, g[1] + l.y);
    outln!("  right edge  E {:.2} N {:.2}", g[0] + r.x, g[1] + r.y);
    Ok(())
}

fn where_cmd(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    a.only(&["--build"])?;
    let v = a.positional.get(1).ok_or("where needs a grid point: where TRACK E,N")?;
    let at = parse_grid(v).ok_or(format!("{v:?}: a grid point E,N [m]"))?;
    let b = Built::load(&server.ws, &e.info, Build::parse(a.get("--build"))?)?;
    let (st, len) = (b.track.stations(), b.track.length());
    let o = b.origin();
    let (x, y) = (at[0] - o[0], at[1] - o[1]);
    let p = geometry::locate(st, len, x, y);
    outln!("{} {} build: E {:.2} N {:.2} (track x {x:.2} y {y:.2})", e.info.id, b.build.name(), at[0], at[1]);
    outln!("  s {:.1} m, {:.2} m {} of the centreline (offset {:+.2}, left +); nearest station {} (s {:.1})", p.s, p.offset.abs(), if p.offset >= 0.0 { "left" } else { "right" }, p.offset, p.station, st[p.station].s);
    let (to_left, to_right) = (p.half - p.offset, p.half + p.offset);
    if to_left >= 0.0 && to_right >= 0.0 {
        outln!("  on the asphalt ({:.2} m wide): {to_left:.2} m from the left edge, {to_right:.2} m from the right", 2.0 * p.half);
    } else {
        let (side, by, k) = if to_left < 0.0 { ("left", -to_left, 1) } else { ("right", -to_right, 0) };
        let strip = b.track.kerb_strip(p.station)[k];
        let what = match b.track.kerb_kinds()[p.station][k] {
            Some(kind) if by <= strip => format!("on the {} kerb ({strip:.2} m)", kind.name()),
            Some(kind) => format!("past the {} kerb ({strip:.2} m)", kind.name()),
            None => "no kerb there".to_string(),
        };
        outln!("  beyond the {side} edge by {by:.2} m ({what}); {:.2} m from the other edge", if k == 1 { to_right } else { to_left });
    }
    outln!("    left:  {}", side_text(&b, p.station, 1));
    outln!("    right: {}", side_text(&b, p.station, 0));
    outln!("  corner {}", b.corner_at(p.s).map_or("-", |n| n.name.as_str()));
    let others: Vec<String> = apex_track_import::apply::legs_near(st, len, (x, y))
        .into_iter()
        .filter(|l| ((l.0 - p.s).rem_euclid(len)).min((p.s - l.0).rem_euclid(len)) > 20.0 && l.2 < 40.0)
        .map(|l| format!("s {:.1} ({:.1} m away, offset {:+.1})", l.0, l.2, l.1))
        .collect();
    if !others.is_empty() {
        outln!("  other legs of the lap within 40 m: {} (a kerb or run-off edit's end goes to the leg it is beside on its side)", others.join(", "));
    }
    Ok(())
}

pub fn kerb_sources(track_file: &str) -> Vec<String> {
    track_file
        .lines()
        .filter(|l| l.trim_start().starts_with("[[kerb]]"))
        .map(|l| {
            let Some((_, c)) = l.split_once('#') else { return "-".to_string() };
            let c = c.trim();
            let name = c.split(", ").next().unwrap_or("").trim();
            if c.ends_with("by hand") {
                name.to_string()
            } else if c.ends_with("by curvature") {
                "curvature".to_string()
            } else if c.contains(", photo") {
                if name.is_empty() || name == "-" { "photo".to_string() } else { format!("photo ({name})") }
            } else {
                "-".to_string()
            }
        })
        .collect()
}

fn within(s: f64, from: f64, to: f64, len: f64) -> bool {
    (s - from).rem_euclid(len) <= (to - from).rem_euclid(len)
}

fn validate_cmd(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    use apex_track::validate::Limits;
    a.only(&["--build", "--out"])?;
    let b = Built::load(&server.ws, &e.info, Build::parse(a.get("--build"))?)?;
    let report = b.track.validate(&Limits::default());
    let [ox, oy] = b.origin();
    outln!("{} {} build: {}", e.info.id, b.build.name(), report.summary());
    for f in &report.findings {
        outln!("  {}  grid {:.1},{:.1}", f.describe(), f.at.x + ox, f.at.y + oy);
    }
    if let Some(path) = a.get("--out") {
        let list: Vec<Value> = report
            .findings
            .iter()
            .map(|f| {
                serde_json::json!({
                    "kind": f.kind.name(), "severity": f.severity.name(), "mesh": f.mesh, "s": f.s,
                    "at": [f.at.x, f.at.y, f.at.z], "grid": [f.at.x + ox, f.at.y + oy],
                    "value": f.value, "unit": f.kind.unit(), "limit": f.limit, "count": f.count, "what": f.kind.what(),
                })
            })
            .collect();
        let c = &report.checked;
        let doc = serde_json::json!({
            "track": e.info.id, "build": b.build.name(), "summary": report.summary(),
            "checked": {"track_triangles": c.track_triangles, "terrain_triangles": c.terrain_triangles, "track_pieces": c.track_pieces, "stations": c.stations, "surface_samples": c.surface_samples},
            "findings": list,
        });
        std::fs::write(path, serde_json::to_string_pretty(&doc).unwrap_or_default()).map_err(|err| format!("{path}: {err}"))?;
        outln!("wrote {path}");
    }
    Ok(())
}

fn kerbs_cmd(server: &Server, e: &Entry, a: &Args) -> Result<(), String> {
    a.only(&["--build", "--from", "--to"])?;
    let build = Build::parse(a.get("--build"))?;
    let b = Built::load(&server.ws, &e.info, build)?;
    let len = b.track.length();
    let range = match (a.num("--from")?, a.num("--to")?) {
        (Some(f), Some(t)) => Some((f.rem_euclid(len), t.rem_euclid(len))),
        (None, None) => None,
        _ => return Err("kerbs: --from and --to together".into()),
    };
    let (dir, file) = server.ws.build_files(&e.info, build);
    let track_path = dir.join(&file);
    let text = std::fs::read_to_string(&track_path).map_err(|err| format!("{}: {err}", track_path.display()))?;
    let def = &b.track.definition;
    let sources = kerb_sources(&text);
    let meets = |from: f64, to: f64| range.is_none_or(|(rf, rt)| within(from, rf, rt, len) || within(rf, from, to, len));
    let what = range.map_or(String::new(), |(f, t)| format!(", s {f:.0} .. {t:.0}"));
    if def.kerbs.is_empty() {
        let rule = b.track.kerbs();
        let runs = apex_track_import::kerbs::curvature_runs(rule, len / rule.len().max(1) as f64);
        outln!("{} {} build{what}: no [[kerb]] list; the curvature rule's kerbs:", e.info.id, b.build.name());
        for (side, from, to, l) in runs.into_iter().filter(|r| meets(r.1, r.2)) {
            outln!("  {:<5} s {from:>7.1} .. {to:>7.1}  {l:>5.0} m  width {:.2} m  raised  curvature", if side == 1 { "left" } else { "right" }, def.kerb_width);
        }
    } else {
        let shown: Vec<(usize, &apex_track::KerbDefinition)> = def.kerbs.iter().enumerate().filter(|(_, k)| meets(k.from, k.to)).collect();
        let metres: f64 = 0.0 + shown.iter().map(|(_, k)| (k.to - k.from).rem_euclid(len)).sum::<f64>();
        outln!("{} {} build{what}: {} of {} kerbs, {metres:.0} m (side, s from .. to, length, width beyond the edge, kind, source)", e.info.id, b.build.name(), shown.len(), def.kerbs.len());
        for (i, k) in shown {
            outln!(
                "  {:<5} s {:>7.1} .. {:>7.1}  {:>5.0} m  width {:.2} m  {:<6}  {}",
                k.side.name(),
                k.from,
                k.to,
                (k.to - k.from).rem_euclid(len),
                k.width.unwrap_or(def.kerb_width),
                k.kind.name(),
                sources.get(i).map_or("-", String::as_str)
            );
        }
    }
    let diag = server.ws.diagnostics_dir(&e.info, build);
    let track_time = std::fs::metadata(&track_path).and_then(|m| m.modified()).ok();
    let mut any = false;
    for name in ["kerbs.png", "runoff.png"] {
        let path = diag.join(name);
        if !path.is_file() {
            continue;
        }
        any = true;
        outln!("\n{}: the lap straightened, rows of {:.0} m, {} m a pixel along (row = floor(s / 500), x = (s - 500 * row) / {}); each row the left side above (outside at the top), the right below, ticks every 50 m", server.ws.rel(&path), strip::ROW_M, strip::PX_ALONG, strip::PX_ALONG);
        let stale = std::fs::metadata(&path).and_then(|m| m.modified()).ok().zip(track_time).and_then(|(p, t)| t.duration_since(p).ok()).filter(|d| d.as_secs() > 600);
        if let Some(d) = stale {
            outln!("  (made {} min before the build's track file: it may be from an older build)", d.as_secs() / 60);
        }
        if name == "kerbs.png" {
            outln!("  marks: cyan the curvature rule's kerbs (1 m in); yellow raised, orange flat, white by curvature or by hand: their width out and 1.2 m in; magenta the paint's outer edge; purple the photo unreadable");
        }
        if let Some((f, t)) = range {
            let img = strip::read_png(&std::fs::read(&path).map_err(|err| format!("{}: {err}", path.display()))?)?;
            match strip::crop(&img, len, f, t, MAX_PX) {
                Ok(c) => {
                    let out = server.ws.editor_dir(&e.info.id).join("kerbs").join(format!("{}_{}_{f:04.0}-{t:04.0}.png", build.name(), name.trim_end_matches(".png")));
                    strip::write_png(&out, &c)?;
                    outln!("  s {f:.0} .. {t:.0} cropped ({} x {} px): {}", c.w, c.h, server.ws.rel(&out));
                }
                Err(err) => outln!("  not cropped: {err}"),
            }
        }
    }
    if !any {
        outln!("\nno kerbs.png or runoff.png in {} (the importer writes them where the recipe measures kerbs or run-off in the photo; {})", server.ws.rel(&diag), if build == Build::Current { "a current build's from the last track-editor build --apply" } else { "track-editor preview makes them" });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lap_distances_and_offsets() {
        assert_eq!(parse_s_offset("1640"), Some((1640.0, 0.0)));
        assert_eq!(parse_s_offset("1640:-3.5"), Some((1640.0, -3.5)));
        assert_eq!(parse_s_offset("x:1"), None);
        assert_eq!(parse_grid("512790.1, 5189620.3"), Some([512_790.1, 5_189_620.3]));
        assert_eq!(parse_grid("512790.1"), None);
    }

    #[test]
    fn kerb_sources_from_the_track_file() {
        let text = "[[kerb]] # Circuit de Nevers Magny-Cours, 71 m, photo, rgb [206, 146, 141]\nside = \"left\"\n\
                    [[kerb]] # Adelaide, 41 m, by curvature\n[[kerb]] # hand edit k7, 41 m, by hand\n[[kerb]] # -, 15 m, photo, rgb [1, 2, 3]\n[[kerb]]\n";
        assert_eq!(kerb_sources(text), ["photo (Circuit de Nevers Magny-Cours)", "curvature", "hand edit k7", "photo", "-"]);
    }

    #[test]
    fn the_lines_that_matter() {
        assert!(matters("  width capped at 31 stations (to 12.0 m at the least) where the centre bends as tight as 7.9 m"));
        assert!(matters("  edit kerb k21: applied, deleted on the left"));
        assert!(matters("  [warn] something"));
        assert!(matters("  edges from the aerial photo at 92 % of station sides, from mapped grass at 0 %"));
        assert!(!matters("  [ok]   width 9.0 .. 13.9 m"));
        assert!(!matters("dtm: 12 tiles"));
    }
}
