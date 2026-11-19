//! track-editor: a local web editor for imported tracks (APE-412).
//!
//! Usage:
//!   track-editor serve [--port 8417] [--web DIR]   the editor at http://127.0.0.1:8417
//!   track-editor geometry TRACK [--build current|preview]   a build's geometry JSON to stdout
//!
//! Run from the repository (it finds `data/` upwards from the current
//! directory). The server listens on 127.0.0.1 only. The API is in
//! docs/TRACK_EDITOR.md; the browser UI is the static files in
//! `tools/track-editor/web/` (plain ES modules, no build step), read from
//! disk on every request so an edit shows on reload.

// The skeleton's helpers (request bodies, events, frame conversions) are
// for the API still being filled in (APE-414, APE-415).
#![allow(dead_code)]

mod geometry;
mod http;
mod tiles;
mod workspace;

use http::{Request, Response};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use workspace::{Build, Frame, Workspace};

const USAGE: &str = "usage: track-editor serve [--port N] [--web DIR] | track-editor geometry TRACK [--build current|preview]";

/// Default port.
const PORT: u16 = 8417;

/// What the server keeps between requests.
struct State {
    ws: Workspace,
    web: PathBuf,
    /// Aerial photos by track id (they are large: read once).
    photos: Mutex<HashMap<String, Arc<apex_track_import::geotiff::Photo>>>,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let ws = Workspace::find()?;
    match args.first().map(String::as_str) {
        Some("serve") => {
            let mut port = PORT;
            let mut web = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("web");
            let mut it = args[1..].iter();
            while let Some(a) = it.next() {
                match a.as_str() {
                    "--port" => port = it.next().ok_or(USAGE)?.parse()?,
                    "--web" => web = PathBuf::from(it.next().ok_or(USAGE)?),
                    other => return Err(format!("{other}: unexpected; {USAGE}").into()),
                }
            }
            let state = Arc::new(State { ws, web, photos: Mutex::new(HashMap::new()) });
            let addr = format!("127.0.0.1:{port}");
            println!("track-editor: http://{addr}/ (data in {}, UI from {})", state.ws.data.display(), state.web.display());
            http::serve(&addr, move |r| route(&state, r))?;
            Ok(())
        }
        Some("geometry") => {
            let id = args.get(1).ok_or(USAGE)?;
            let build = Build::parse(args.iter().position(|a| a == "--build").and_then(|k| args.get(k + 1)).map(String::as_str))?;
            let t = ws.track(id)?;
            println!("{}", geometry::geometry(&ws, &t, build)?);
            Ok(())
        }
        _ => Err(USAGE.into()),
    }
}

fn route(state: &State, r: Request) -> Response {
    let seg = r.segments();
    let result = match (r.method.as_str(), seg.as_slice()) {
        ("GET" | "HEAD", []) => Ok(static_file(&state.web, "index.html")),
        ("GET" | "HEAD", ["api", "tracks"]) => Ok(Response::json(&state.ws.tracks())),
        ("GET" | "HEAD", ["api", "track", id, "geometry"]) => {
            Build::parse(r.param("build")).and_then(|b| state.ws.track(id).and_then(|t| geometry::geometry(&state.ws, &t, b))).map(|v| Response::json(&v))
        }
        ("GET" | "HEAD", ["api", "track", id, "tile", layer, z, x, y]) => tile(state, id, layer, z, x, y.trim_end_matches(".png"), &r),
        ("GET" | "HEAD", rest) if !rest.is_empty() && rest[0] != "api" => Ok(static_file(&state.web, &rest.join("/"))),
        _ => Ok(Response::not_found()),
    };
    result.unwrap_or_else(|e| Response::error(400, &e))
}

/// A file from the UI folder (no `..`).
fn static_file(web: &Path, rel: &str) -> Response {
    if rel.split('/').any(|p| p == ".." || p.contains('\\') || p.contains(':')) {
        return Response::not_found();
    }
    match std::fs::read(web.join(rel)) {
        Ok(b) => Response::bytes(200, http::content_type(rel), b),
        Err(_) => Response::not_found(),
    }
}

/// `/api/track/{id}/tile/{layer}/{z}/{x}/{y}.png`.
fn tile(state: &State, id: &str, layer: &str, z: &str, x: &str, y: &str, r: &Request) -> Result<Response, String> {
    let (z, tx, ty): (i32, i64, i64) = (z.parse().map_err(|_| "bad z")?, x.parse().map_err(|_| "bad x")?, y.parse().map_err(|_| "bad y")?);
    if !(-6..=4).contains(&z) {
        return Err(format!("level {z} is outside -6 ..= 4"));
    }
    let t = state.ws.track(id)?;
    let build = Build::parse(r.param("build"))?;
    let (data_dir, file) = state.ws.build_files(&t, build);
    let grid = t.epsg.and_then(geometry::grid_of).ok_or("no source grid")?;
    let frame = Frame::of_build(&data_dir, &file, grid)?;
    match layer {
        "photo" => {
            let photo = photo(state, &t)?;
            let rgba = tiles::photo_tile(&photo, z, tx, ty, [frame.origin[0], frame.origin[1]]);
            Ok(Response::bytes(200, "image/png", tiles::png_rgba(tiles::TILE, tiles::TILE, &rgba)))
        }
        other => Err(format!("no layer {other:?}")),
    }
}

/// The track's aerial photo, read once.
fn photo(state: &State, t: &workspace::TrackInfo) -> Result<Arc<apex_track_import::geotiff::Photo>, String> {
    if let Some(p) = state.photos.lock().map_err(|_| "lock")?.get(&t.id) {
        return Ok(Arc::clone(p));
    }
    let raw = t.raw.as_ref().ok_or("no raw folder")?;
    let path = state.ws.data.parent().unwrap_or(Path::new(".")).join(raw).join(apex_track_import::photo::file_name());
    let bytes = std::fs::read(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    let p = Arc::new(apex_track_import::geotiff::Photo::read(&bytes).map_err(|e| format!("{}: {e}", path.display()))?);
    state.photos.lock().map_err(|_| "lock")?.insert(t.id.clone(), Arc::clone(&p));
    Ok(p)
}
