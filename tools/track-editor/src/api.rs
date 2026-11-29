use crate::events::{self, Hub};
use crate::geometry::{self, Built};
use crate::http::{self, Request, Response};
use crate::jobs::{self, Jobs, Kind, Spec, Target};
use crate::notes::{Notes, Status};
use crate::rasters::{Level, Pyramid, RasterCache};
use crate::tiles::{self, Layer, Sources, View};
use crate::util::{mtime_ms, write_atomic};
use crate::workspace::{Build, Frame, TrackInfo, Workspace};
use apex_track_import::edits::Edits;
use serde_json::{Value, json};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

#[derive(Debug, Clone)]
pub struct Entry {
    pub info: TrackInfo,
    pub photo: Option<PathBuf>,
    pub band: fn([u8; 3]) -> f32,
    pub dtm: Option<PathBuf>,
    pub dsm: Option<PathBuf>,
}

type TileKey = (String, Build, Layer, i32, i64, i64, [u64; 2]);
type Tile = (&'static str, Arc<Vec<u8>>);
type FrameAt = ([Option<u64>; 2], Option<Frame>);

const TILE_CACHE: usize = 3000;

#[derive(Debug)]
pub struct Server {
    pub ws: Workspace,
    pub web: PathBuf,
    pub rasters: RasterCache,
    pub hub: Arc<Hub>,
    pub jobs: Arc<Jobs>,
    pub exe_dir: Option<PathBuf>,
    tracks: Mutex<Option<(Instant, Vec<Entry>)>>,
    frames: Mutex<HashMap<PathBuf, FrameAt>>,
    tiles: Mutex<HashMap<TileKey, Tile>>,
    files: Mutex<()>,
}

type Answer = Result<Response, Response>;

fn bad(msg: impl std::fmt::Display) -> Response {
    Response::error(400, &msg.to_string())
}

fn not_found(msg: impl std::fmt::Display) -> Response {
    Response::error(404, &msg.to_string())
}

impl Server {
    pub fn new(ws: Workspace, web: PathBuf) -> Self {
        Self {
            ws,
            web,
            rasters: RasterCache::default(),
            hub: Arc::new(Hub::default()),
            jobs: Arc::new(Jobs::default()),
            exe_dir: std::env::current_exe().ok().and_then(|p| p.parent().map(Path::to_path_buf)),
            tracks: Mutex::new(None),
            frames: Mutex::new(HashMap::new()),
            tiles: Mutex::new(HashMap::new()),
            files: Mutex::new(()),
        }
    }

    pub fn entries(&self) -> Vec<Entry> {
        let mut cache = self.tracks.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if let Some((at, list)) = cache.as_ref()
            && at.elapsed() < Duration::from_secs(2)
        {
            return list.clone();
        }
        let list: Vec<Entry> = self
            .ws
            .tracks()
            .into_iter()
            .map(|info| {
                let raw = self.ws.raw_dir(&info);
                let recipe = self.ws.recipe(&info).ok().map(|(_, r)| r);
                let file = |name: Option<String>| raw.as_ref().zip(name).map(|(r, n)| r.join(n)).filter(|p| p.is_file());
                let service = recipe.as_ref().map(|r| apex_track_import::photo::Service::of(r.terrain));
                Entry {
                    photo: file(service.map(|s| s.file_name())),
                    band: service.map_or(apex_track_import::photo::asphaltness, |s| s.asphaltness()),
                    dtm: file(recipe.as_ref().map(|r| r.dtm.clone())),
                    dsm: file(recipe.as_ref().map(|r| r.dsm.clone())),
                    info,
                }
            })
            .collect();
        *cache = Some((Instant::now(), list.clone()));
        list
    }

    pub fn entry(&self, id: &str) -> Result<Entry, Response> {
        self.entries().into_iter().find(|e| e.info.id == id).ok_or_else(|| not_found(format!("no track {id:?}")))
    }

    pub fn frame(&self, t: &TrackInfo, build: Build) -> Option<Frame> {
        let grid = t.epsg.and_then(geometry::grid_of)?;
        let (dir, file) = self.ws.build_files(t, build);
        let track = dir.join(&file);
        let scenery = track.with_file_name(format!("{}.scenery.toml", track.file_stem()?.to_string_lossy()));
        let stamp = [mtime_ms(&track), mtime_ms(&scenery)];
        let mut frames = self.frames.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if let Some((s, f)) = frames.get(&track)
            && *s == stamp
        {
            return *f;
        }
        let f = Frame::of_build(&dir, &file, grid).ok();
        frames.insert(track, (stamp, f));
        f
    }

    pub fn sources(&self, e: &Entry, layer: Layer, build: Build, origin: [f64; 2]) -> Result<Sources, String> {
        let mut s = Sources::default();
        let need = |p: &Option<PathBuf>, what: &str| p.clone().ok_or_else(|| format!("{}: no {what} (data/raw missing?)", e.info.id));
        match layer {
            Layer::Photo | Layer::Asphalt => {
                s.photo = Some(self.rasters.photo(&need(&e.photo, "aerial photo")?)?);
                s.band = Some(e.band);
            }
            Layer::Hillshade | Layer::Slope => s.dtm = Some(self.rasters.float(&need(&e.dtm, "ground model")?)?),
            Layer::Height => {
                s.dtm = Some(self.rasters.float(&need(&e.dtm, "ground model")?)?);
                s.dsm = Some(self.rasters.float(&need(&e.dsm, "surface model")?)?);
            }
            Layer::Heightmap => s.heightmap = Some(self.heightmap(&e.info, build, origin)?),
        }
        Ok(s)
    }

    fn heightmap(&self, t: &TrackInfo, build: Build, origin: [f64; 2]) -> Result<Arc<Pyramid>, String> {
        let (dir, file) = self.ws.build_files(t, build);
        let key = dir.join(&file).with_extension("height");
        self.rasters.float_with(&key, || {
            let track = apex_track::Track::load(&dir, &file).map_err(|e| e.to_string())?;
            let (cols, rows, o, cell) = track.terrain().grid();
            if cols == 0 || rows == 0 {
                return Err(format!("{}: no heightmap", t.id));
            }
            let mut data = vec![0.0f32; cols * rows];
            for r in 0..rows {
                for c in 0..cols {
                    data[r * cols + c] = track.terrain().node_height(c, rows - 1 - r) as f32;
                }
            }
            let level = Level { cols, rows, origin: [origin[0] + o.0 - 0.5 * cell, origin[1] + o.1 + (rows as f64 - 0.5) * cell], pixel: cell, data };
            Ok(Pyramid::from_level(level))
        })
    }

    pub fn route(self: &Arc<Self>, r: &Request) -> Response {
        let seg = r.segments();
        let get = matches!(r.method.as_str(), "GET" | "HEAD");
        let answer = match (r.method.as_str(), seg.as_slice()) {
            (_, []) if get => Ok(static_file(&self.web, "index.html")),
            (_, ["api", "tracks"]) if get => Ok(Response::json(&self.ws.tracks())),
            (_, ["api", "events"]) if get => {
                let rx = self.hub.subscribe();
                Ok(Response::Stream(Box::new(move |w| events::stream(&rx, w))))
            }
            (_, ["api", "jobs"]) if get => Ok(Response::json(&self.jobs.list(r.param("track")).iter().map(jobs::Job::brief).collect::<Vec<_>>())),
            (_, ["api", "jobs", jid]) if get => self.jobs.get(jid).map(|j| Response::json(&j)).ok_or_else(|| not_found(format!("no job {jid:?}"))),
            (_, ["api", "track", id, rest @ ..]) => self.track_route(r, id, rest, get),
            (_, rest) if get && !rest.is_empty() && rest[0] != "api" => Ok(static_file(&self.web, &rest.join("/"))),
            _ => Err(not_found("not found")),
        };
        answer.unwrap_or_else(|e| e)
    }

    fn track_route(self: &Arc<Self>, r: &Request, id: &str, rest: &[&str], get: bool) -> Answer {
        let e = self.entry(id)?;
        let t = &e.info;
        let build = || Build::parse(r.param("build")).map_err(bad);
        match (r.method.as_str(), rest) {
            (_, ["geometry"]) if get => self.geometry(t, build()?),
            (_, ["layers"]) if get => Ok(Response::json(&self.layers(&e))),
            (_, ["tile", layer, z, x, y]) if get => self.tile(&e, layer, z, x, y, build()?),
            (_, ["edits"]) if get => Ok(Response::json(&self.edits_state(t)?)),
            ("PUT", ["edits"]) => self.put_edits(t, r),
            (_, ["notes"]) if get => Ok(Response::json(&self.notes_state(t)?)),
            ("POST", ["notes"]) => self.add_note(t, r),
            ("POST", ["notes", nid, "reply"]) => self.reply_note(t, nid, r),
            ("POST", ["notes", nid, "status"]) => self.note_status(t, nid, r),
            ("POST", ["notes", nid, "hold"]) => self.note_hold(t, nid, r),
            (_, ["picture"]) if get => self.picture(t, r),
            ("POST", ["build"]) => self.start_build(t, r),
            ("POST", ["lap"]) => self.start_lap(t, r),
            (_, ["summary"]) if get => self.summary(t, r),
            (_, ["diagnostics"]) if get => Ok(Response::json(&self.diagnostics(t, build()?))),
            (_, ["diagnostics", file]) if get => self.diagnostic_file(t, build()?, file),
            (_, ["findings"]) if get => crate::findings::findings(&self.ws, t, build()?).map(|v| Response::json(&v)).map_err(not_found),
            (_, ["section"]) if get => crate::section::route(self, &e, r).map(|v| Response::json(&v)).map_err(bad),
            (_, ["recorded"]) if get => Ok(Response::json(&crate::recorded::list(&self.ws, &t.id))),
            ("POST", ["recorded"]) => self.save_recorded(t, r),
            (_, ["recorded", name]) if get => self.check_recorded(t, name, build()?),
            (_, ["mesh"]) if get => crate::mesh::mesh(self, &e, build()?).map(|b| Response::bytes(200, "application/octet-stream", b)).map_err(not_found),
            _ => Err(not_found("not found")),
        }
    }

    fn save_recorded(&self, t: &TrackInfo, r: &Request) -> Answer {
        let name = r.param("name").ok_or_else(|| bad("POST recorded?name=LAP.gpx with the file as the body"))?;
        let text = std::str::from_utf8(&r.body).map_err(|_| bad("a recorded lap is a text file (GPX or CSV)"))?;
        crate::recorded::save(&self.ws, &t.id, name, text).map_err(bad)?;
        Ok(Response::json(&crate::recorded::list(&self.ws, &t.id)))
    }

    fn check_recorded(&self, t: &TrackInfo, name: &str, build: Build) -> Answer {
        let path = crate::recorded::find(&self.ws, &t.id, name).ok_or_else(|| not_found(format!("no recorded lap {name:?} for {}", t.id)))?;
        let text = std::fs::read_to_string(&path).map_err(|e| Response::error(500, &format!("{}: {e}", path.display())))?;
        let b = Built::load(&self.ws, t, build).map_err(not_found)?;
        crate::recorded::check(&self.ws, t, &b, name, &text).map(|v| Response::json(&v)).map_err(bad)
    }

    fn layers(&self, e: &Entry) -> Value {
        let built = |b: Build| {
            let (d, f) = self.ws.build_files(&e.info, b);
            d.join(f).with_extension("height").is_file()
        };
        json!(
            Layer::ALL
                .iter()
                .map(|l| {
                    let ok = match l {
                        Layer::Photo | Layer::Asphalt => e.photo.is_some(),
                        Layer::Hillshade | Layer::Slope => e.dtm.is_some(),
                        Layer::Height => e.dtm.is_some() && e.dsm.is_some(),
                        Layer::Heightmap => built(Build::Current) || built(Build::Preview),
                    };
                    json!({ "name": l.name(), "available": ok })
                })
                .collect::<Vec<_>>()
        )
    }

    fn tile(&self, e: &Entry, layer: &str, z: &str, x: &str, y: &str, build: Build) -> Answer {
        let layer = Layer::parse(layer).map_err(bad)?;
        let y = y.trim_end_matches(".png").trim_end_matches(".jpg");
        let (z, tx, ty): (i32, i64, i64) = (z.parse().map_err(|_| bad("bad z"))?, x.parse().map_err(|_| bad("bad x"))?, y.parse().map_err(|_| bad("bad y"))?);
        if !tiles::LEVELS.contains(&z) {
            return Err(bad(format!("level {z} is outside {} ..= {}", tiles::LEVELS.start(), tiles::LEVELS.end())));
        }
        let origin = match self.frame(&e.info, build) {
            Some(f) => [f.origin[0], f.origin[1]],
            None if layer == Layer::Heightmap => [0.0, 0.0],
            None => return Err(not_found(format!("{}: no {} build with a frame on the grid", e.info.id, build.name()))),
        };
        let key: TileKey = (e.info.id.clone(), build, layer, z, tx, ty, [origin[0].to_bits(), origin[1].to_bits()]);
        if let Some((ct, bytes)) = self.tiles.lock().unwrap_or_else(std::sync::PoisonError::into_inner).get(&key) {
            return Ok(tile_response(ct, bytes).with_header("X-Tile", "cached"));
        }
        let started = Instant::now();
        let src = self.sources(e, layer, build, origin).map_err(not_found)?;
        let view = View::tile(z, tx, ty, origin);
        let rgba = tiles::render(layer, &src, &view).ok_or_else(|| not_found("no data for the layer"))?;
        let (ct, bytes) = if tiles::is_empty(&rgba) { ("", Vec::new()) } else { tiles::encode(view.w, view.h, &rgba) };
        let bytes = Arc::new(bytes);
        let mut cache = self.tiles.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if cache.len() >= TILE_CACHE {
            cache.clear();
        }
        cache.insert(key, (ct, Arc::clone(&bytes)));
        Ok(tile_response(ct, &bytes).with_header("X-Tile", &format!("drawn in {:.1} ms", started.elapsed().as_secs_f64() * 1e3)))
    }

    pub fn edits_state(&self, t: &TrackInfo) -> Result<Value, Response> {
        let path = self.ws.edits_path(t).ok_or_else(|| not_found(format!("{} has no recipe, so no edits file", t.id)))?;
        Ok(edits_state(&self.ws, &path))
    }

    fn put_edits(&self, t: &TrackInfo, r: &Request) -> Answer {
        let path = self.ws.edits_path(t).ok_or_else(|| not_found(format!("{} has no recipe, so no edits file", t.id)))?;
        let body: Value = r.json()?;
        let edits: Edits = serde_json::from_value(body.get("edits").cloned().ok_or_else(|| bad("the body needs `edits`"))?).map_err(|e| bad(format!("edits: {e}")))?;
        edits.check().map_err(bad)?;
        let _held = self.files.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if let Some(base) = body.get("base_mtime") {
            let now = mtime_ms(&path);
            if base.as_u64() != now {
                let mut v = json!({ "error": "the edits file changed since it was read: reload and apply again", "current": edits_state(&self.ws, &path) });
                v["current_mtime"] = json!(now);
                return Err(Response::bytes(409, "application/json", v.to_string().into_bytes()));
            }
        }
        write_atomic(&path, edits.to_toml().as_bytes()).map_err(|e| Response::error(500, &e))?;
        Ok(Response::json(&edits_state(&self.ws, &path)))
    }

    pub fn notes_state(&self, t: &TrackInfo) -> Result<Value, Response> {
        let path = self.ws.notes_path(t).ok_or_else(|| not_found(format!("{} has no recipe, so no notes file", t.id)))?;
        let notes = Notes::load(&path).map_err(|e| Response::error(500, &e))?;
        Ok(json!({ "path": self.ws.rel(&path), "mtime": mtime_ms(&path), "notes": notes.notes }))
    }

    fn change_notes(&self, t: &TrackInfo, f: impl FnOnce(&mut Notes) -> Result<Option<String>, String>) -> Answer {
        let path = self.ws.notes_path(t).ok_or_else(|| not_found(format!("{} has no recipe, so no notes file", t.id)))?;
        let _held = self.files.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        let mut notes = Notes::load(&path).map_err(|e| Response::error(500, &e))?;
        let id = f(&mut notes).map_err(|e| if e.starts_with("no note") { not_found(e) } else { bad(e) })?;
        notes.save(&path).map_err(|e| Response::error(500, &e))?;
        drop(_held);
        let mut v = self.notes_state(t)?;
        if let Some(id) = id {
            v["id"] = json!(id);
        }
        Ok(Response::json(&v))
    }

    fn add_note(&self, t: &TrackInfo, r: &Request) -> Answer {
        let b: Value = r.json()?;
        let text = b["text"].as_str().ok_or_else(|| bad("the body needs `text`"))?.to_string();
        let author = b["author"].as_str().unwrap_or("jacob").to_string();
        let at = b["at"].as_array().and_then(|a| Some([a.first()?.as_f64()?, a.get(1)?.as_f64()?]));
        let s = b["s"].as_f64();
        let title = b["title"].as_str().map(str::to_string);
        let (at, s) = place_note(&self.ws, t, at, s).map_err(bad)?;
        self.change_notes(t, |n| n.add(at, s, &text, &author, title.as_deref()).map(Some))
    }

    fn reply_note(&self, t: &TrackInfo, nid: &str, r: &Request) -> Answer {
        let b: Value = r.json()?;
        let text = b["text"].as_str().ok_or_else(|| bad("the body needs `text`"))?.to_string();
        let author = b["author"].as_str().unwrap_or("agent").to_string();
        let edits: Vec<String> = b["edits"].as_array().map(|a| a.iter().filter_map(|v| v.as_str().map(str::to_string)).collect()).unwrap_or_default();
        let status = b["status"].as_str().map(Status::parse).transpose().map_err(bad)?;
        self.change_notes(t, |n| n.reply(nid, &text, &author, edits, status).map(|()| None))
    }

    fn note_status(&self, t: &TrackInfo, nid: &str, r: &Request) -> Answer {
        let b: Value = r.json()?;
        let status = Status::parse(b["status"].as_str().ok_or_else(|| bad("the body needs `status`"))?).map_err(bad)?;
        self.change_notes(t, |n| n.set_status(nid, status).map(|()| None))
    }

    fn note_hold(&self, t: &TrackInfo, nid: &str, r: &Request) -> Answer {
        let b: Value = r.json()?;
        let hold = b["hold"].as_bool().ok_or_else(|| bad("the body needs `hold`: true or false"))?;
        self.change_notes(t, |n| n.set_hold(nid, hold).map(|()| None))
    }

    fn picture(&self, t: &TrackInfo, r: &Request) -> Answer {
        let rel = r.param("path").ok_or_else(|| bad("picture?path=out/track-editor/<id>/....png"))?;
        let own = format!("{}/", self.ws.rel(&self.ws.editor_dir(&t.id)));
        if !crate::notes::picture_path_ok(rel) || !rel.starts_with(&own) {
            return Err(bad(format!("{rel:?}: a .png under {own}")));
        }
        let path = self.ws.root().join(rel);
        std::fs::read(&path).map(|b| Response::bytes(200, "image/png", b)).map_err(|_| not_found(format!("no {rel}")))
    }

    pub fn build_spec(&self, t: &TrackInfo, target: Target, edits: bool) -> Result<Spec, String> {
        let recipe = t.recipe.clone().ok_or_else(|| format!("{} has no import recipe", t.id))?;
        let dir = self.ws.editor_dir(&t.id);
        std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        let summary = dir.join(format!("{}-summary.json", target.name()));
        let program = jobs::editor_exe();
        let args = jobs::build_args(&recipe, target, &self.ws.preview_dir(&t.id), &summary, edits);
        Ok(Spec { kind: Kind::Build, track: t.id.clone(), target: target.name().into(), program, args, cwd: self.ws.root(), summary })
    }

    pub fn lap_spec(&self, t: &TrackInfo, build: Build, laps: u32) -> Result<Spec, String> {
        if !(1..=jobs::MAX_LAPS).contains(&laps) {
            return Err(format!("laps {laps}: 1 .. {}", jobs::MAX_LAPS));
        }
        let (dir, file) = self.ws.build_files(t, build);
        if !dir.join(&file).is_file() {
            return Err(format!("{}: not built ({} build)", dir.join(&file).display(), build.name()));
        }
        let track = match build {
            Build::Current => file,
            Build::Preview => std::path::absolute(dir.join(&file)).map_err(|e| e.to_string())?.to_string_lossy().into_owned(),
        };
        let out = self.ws.editor_dir(&t.id);
        std::fs::create_dir_all(&out).map_err(|e| format!("{}: {e}", out.display()))?;
        let summary = out.join(format!("lap-{}-summary.json", build.name()));
        let replay = out.join("laps").join(format!("lap-{}.replay", jobs::JOB));
        std::fs::create_dir_all(out.join("laps")).map_err(|e| format!("{}: {e}", out.join("laps").display()))?;
        let (program, mut args) = jobs::drive_program(self.exe_dir.as_deref());
        args.extend(jobs::lap_args(laps, &track, &summary, &replay));
        Ok(Spec { kind: Kind::Lap, track: t.id.clone(), target: build.name().into(), program, args, cwd: self.ws.root(), summary })
    }

    fn start_build(&self, t: &TrackInfo, r: &Request) -> Answer {
        let b: Value = if r.body.is_empty() { json!({}) } else { r.json()? };
        let target = Target::parse(b["target"].as_str().unwrap_or("preview")).map_err(bad)?;
        if target == Target::Apply && b["confirm"] != json!(true) {
            return Err(bad(
                "apply rebuilds the track into data/: that changes the FF1600 envelope's frozen track inputs (cargo xtask envelope then needs review, and saving it needs Jacob's approval). Send \"confirm\": true to apply.",
            ));
        }
        let spec = self.build_spec(t, target, b["edits"].as_bool().unwrap_or(true)).map_err(bad)?;
        self.jobs.start(spec, &self.hub).map(|j| Response::json(&j)).map_err(|e| Response::error(409, &e))
    }

    fn start_lap(&self, t: &TrackInfo, r: &Request) -> Answer {
        let b: Value = if r.body.is_empty() { json!({}) } else { r.json()? };
        let build = Build::parse(b["build"].as_str()).map_err(bad)?;
        let laps = b["laps"].as_u64().unwrap_or(1) as u32;
        let spec = self.lap_spec(t, build, laps).map_err(bad)?;
        self.jobs.start(spec, &self.hub).map(|j| Response::json(&j)).map_err(|e| Response::error(409, &e))
    }

    fn geometry(&self, t: &TrackInfo, build: Build) -> Answer {
        let (dir, file) = self.ws.build_files(t, build);
        if build == Build::Preview && !dir.join(file).is_file() {
            return Ok(Response::no_content());
        }
        geometry::geometry(&self.ws, t, build).map(|v| Response::json(&v)).map_err(not_found)
    }

    fn summary(&self, t: &TrackInfo, r: &Request) -> Answer {
        let target = r.param("target").unwrap_or("preview");
        if !["preview", "apply", "lap"].contains(&target) {
            return Err(bad(format!("target {target:?} is preview, apply or lap")));
        }
        let path = self.ws.editor_dir(&t.id).join(format!("{target}-summary.json"));
        if !path.is_file() {
            return Ok(Response::no_content());
        }
        let text = std::fs::read_to_string(&path).map_err(|_| not_found(format!("no {target} summary yet")))?;
        let v: Value = serde_json::from_str(&text).map_err(|e| Response::error(500, &format!("{}: {e}", path.display())))?;
        Ok(Response::json(&json!({ "path": self.ws.rel(&path), "mtime": mtime_ms(&path), "summary": v })))
    }

    pub fn diagnostics(&self, t: &TrackInfo, build: Build) -> Value {
        let dir = self.ws.diagnostics_dir(t, build);
        let mut files: Vec<Value> = std::fs::read_dir(&dir)
            .map(|d| {
                d.filter_map(Result::ok)
                    .filter(|f| f.path().is_file())
                    .map(|f| json!({ "name": f.file_name().to_string_lossy(), "size": f.metadata().map(|m| m.len()).unwrap_or(0), "mtime": mtime_ms(&f.path()) }))
                    .collect()
            })
            .unwrap_or_default();
        files.sort_by(|a, b| a["name"].as_str().cmp(&b["name"].as_str()));
        json!({ "build": build.name(), "dir": self.ws.rel(&dir), "files": files })
    }

    fn diagnostic_file(&self, t: &TrackInfo, build: Build, file: &str) -> Answer {
        if file.is_empty() || file.contains(['/', '\\', ':']) || file.starts_with('.') {
            return Err(bad("a file name in the diagnostics folder"));
        }
        let path = self.ws.diagnostics_dir(t, build).join(file);
        std::fs::read(&path).map(|b| Response::bytes(200, http::content_type(file), b)).map_err(|_| not_found(format!("no {}", self.ws.rel(&path))))
    }
}

fn tile_response(ct: &str, bytes: &[u8]) -> Response {
    if bytes.is_empty() { Response::bytes(204, "image/png", Vec::new()) } else { Response::bytes(200, ct, bytes.to_vec()) }
}

pub fn edits_state(ws: &Workspace, path: &Path) -> Value {
    let text = std::fs::read_to_string(path).unwrap_or_default();
    let (edits, error) = match Edits::parse(&text) {
        Ok(e) => (serde_json::to_value(&e).unwrap_or_default(), None),
        Err(e) => (Value::Null, Some(e)),
    };
    json!({ "path": ws.rel(path), "mtime": mtime_ms(path), "text": text, "edits": edits, "error": error })
}

pub fn place_note(ws: &Workspace, t: &TrackInfo, at: Option<[f64; 2]>, s: Option<f64>) -> Result<([f64; 2], Option<f64>), String> {
    match (at, s) {
        (Some(at), Some(s)) => Ok((at, Some(s))),
        (Some(at), None) => {
            let s = Built::load(ws, t, Build::Current).ok().and_then(|b| {
                let [x, y] = b.frame?.frame_point(at[0], at[1]);
                Some((b.track.stations()[b.nearest(x, y)].s * 10.0).round() / 10.0)
            });
            Ok((at, s))
        }
        (None, Some(s)) => {
            let b = Built::load(ws, t, Build::Current)?;
            let f = b.frame.ok_or("the current build has no frame on the grid")?;
            let q = &b.track.stations()[b.station_at(s)];
            Ok((f.grid_point(q.centre.x, q.centre.y), Some(s)))
        }
        (None, None) => Err("a note needs `at` (a grid point) or `s`".into()),
    }
}

fn static_file(web: &Path, rel: &str) -> Response {
    if rel.split('/').any(|p| p == ".." || p.contains('\\') || p.contains(':')) {
        return Response::not_found();
    }
    match std::fs::read(web.join(rel)) {
        Ok(b) => Response::bytes(200, http::content_type(rel), b),
        Err(_) => Response::not_found(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read, Write};
    use std::net::{TcpListener, TcpStream};

    fn temp_workspace(tag: &str) -> PathBuf {
        let root = std::env::temp_dir().join(format!("track-editor-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let import = root.join("data").join("tracks").join("import");
        std::fs::create_dir_all(&import).unwrap();
        let recipe = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/tracks/import/zandvoort.toml");
        std::fs::copy(recipe, import.join("zandvoort.toml")).unwrap();
        root
    }

    fn call(addr: &str, method: &str, path: &str, body: &str) -> (u16, Value) {
        let mut s = TcpStream::connect(addr).unwrap();
        write!(s, "{method} {path} HTTP/1.1\r\nHost: a\r\nContent-Length: {}\r\n\r\n{body}", body.len()).unwrap();
        let mut answer = String::new();
        s.read_to_string(&mut answer).unwrap();
        let status = answer[9..12].parse().unwrap();
        let body = answer.split_once("\r\n\r\n").map_or("", |b| b.1);
        (status, serde_json::from_str(body).unwrap_or(Value::Null))
    }

    #[test]
    fn edits_and_notes_over_http() {
        let root = temp_workspace("http");
        let server = Arc::new(Server::new(Workspace::at(&root), root.join("web")));
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap().to_string();
        drop(listener);
        let s2 = Arc::clone(&server);
        let a2 = addr.clone();
        std::thread::spawn(move || http::serve(&a2, move |r| s2.route(&r)));
        for _ in 0..100 {
            if TcpStream::connect(&addr).is_ok() {
                break;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        let (st, v) = call(&addr, "GET", "/api/track/zandvoort/edits", "");
        assert_eq!(st, 200, "{v}");
        assert_eq!(v["mtime"], Value::Null);
        assert_eq!(v["path"], "data/tracks/edits/zandvoort.edits.toml");
        let put = r#"{"edits": {"edge": [{"id": "e1", "side": "left", "points": [[97410.0, 489420.0], [97425.25, 489455.5]], "note": "behind the wall"}]}, "base_mtime": null}"#;
        let (st, v) = call(&addr, "PUT", "/api/track/zandvoort/edits", put);
        assert_eq!(st, 200, "{v}");
        let mtime = v["mtime"].as_u64().unwrap();
        assert!(v["text"].as_str().unwrap().contains("[97425.25, 489455.50]"));
        let (_, got) = call(&addr, "GET", "/api/track/zandvoort/edits", "");
        assert_eq!(got["edits"]["edge"][0]["id"], "e1");
        assert_eq!(got["edits"]["edge"][0]["enabled"], true);
        let (st, v) = call(&addr, "PUT", "/api/track/zandvoort/edits", put);
        assert_eq!(st, 409, "{v}");
        assert_eq!(v["current"]["mtime"], mtime);
        let ok = put.replace("null}", &format!("{mtime}}}"));
        assert_eq!(call(&addr, "PUT", "/api/track/zandvoort/edits", &ok).0, 200);
        let (st, v) = call(&addr, "PUT", "/api/track/zandvoort/edits", r#"{"edits": {"edge": [{"id": "e1", "side": "both", "points": [[0, 0], [1, 1]]}]}}"#);
        assert_eq!(st, 400);
        assert!(v["error"].as_str().unwrap().contains("left or right"));
        let (st, v) = call(&addr, "POST", "/api/track/zandvoort/notes", r#"{"at": [97500.5, 489600.25], "text": "Kerb missing", "author": "jacob"}"#);
        assert_eq!(st, 200, "{v}");
        assert_eq!(v["id"], "n1");
        let (st, v) = call(&addr, "POST", "/api/track/zandvoort/notes/n1/reply", r#"{"text": "Added k1", "author": "agent", "edits": ["k1"]}"#);
        assert_eq!(st, 200, "{v}");
        assert_eq!(v["notes"][0]["status"], "answered");
        assert_eq!(call(&addr, "POST", "/api/track/zandvoort/notes/n1/status", r#"{"status": "resolved"}"#).0, 200);
        assert_eq!(call(&addr, "POST", "/api/track/zandvoort/notes/n7/status", r#"{"status": "resolved"}"#).0, 404);
        let (_, v) = call(&addr, "GET", "/api/track/zandvoort/notes", "");
        assert_eq!(v["notes"][0]["thread"][1]["edits"][0], "k1");
        assert_eq!(v["notes"][0]["status"], "resolved");
        let (st, v) = call(&addr, "POST", "/api/track/zandvoort/build", r#"{"target": "apply"}"#);
        assert_eq!(st, 400);
        assert!(v["error"].as_str().unwrap().contains("envelope"));
        assert_eq!(call(&addr, "GET", "/api/track/nowhere/edits", "").0, 404);
        assert_eq!(call(&addr, "GET", "/api/track/zandvoort/geometry?build=preview", ""), (204, Value::Null), "no preview built yet");
        assert_eq!(call(&addr, "GET", "/api/track/zandvoort/summary?target=preview", ""), (204, Value::Null), "no build summary yet");
        let summary = root.join("out").join("track-editor").join("zandvoort").join("preview-summary.json");
        std::fs::create_dir_all(summary.parent().unwrap()).unwrap();
        std::fs::write(&summary, r#"{"lap_m": 4256.0}"#).unwrap();
        let (st, v) = call(&addr, "GET", "/api/track/zandvoort/summary?target=preview", "");
        assert_eq!((st, &v["summary"]["lap_m"]), (200, &Value::from(4256.0)));
        let previewed = || server.ws.tracks().iter().find(|t| t.id == "zandvoort").map(|t| t.previewed);
        assert_eq!(previewed(), Some(false));
        let preview = server.ws.preview_dir("zandvoort");
        std::fs::create_dir_all(&preview).unwrap();
        std::fs::write(preview.join("zandvoort.toml"), "").unwrap();
        assert_eq!(previewed(), Some(true), "a preview build opens in the editor before it is applied");
        let _ = std::fs::remove_dir_all(&root);
    }
}
