//! track-editor: a local web editor for imported tracks (APE-412), and the
//! command line an agent uses to see and change the same things. The one
//! program that imports a track (APE-435): the importer itself is the
//! `apex-track-import` library, which `build` and `fetch` run.
//!
//! Usage:
//!   track-editor serve [--port 8417] [--web DIR]   the editor at http://127.0.0.1:8417
//!   track-editor build TRACK [--apply] [--out DIR] [--no-edits | --edits FILE] [--summary FILE]
//!       a preview build into out/track-editor/<id>/preview/ (--apply: into data/, the library entry)
//!   track-editor fetch TRACK [--dry-run] [--force] [--far] [--yes]   download a recipe's inputs
//!   track-editor new search|raceways|sources|recipe ...   a new circuit, the wizard's steps
//!   track-editor geometry TRACK [--build current|preview]   a build's geometry JSON to stdout
//!   track-editor render TRACK (--at S [--offset D] | --center X,Y | --grid E,N) [--size METRES]
//!       [--px N] [--layers photo,...] [--overlays track,...] [--build current|preview] [--compare] OUT.png
//!   track-editor notes TRACK [--all]          open notes, with a picture of each
//!   track-editor note TRACK add (--at E,N | --s S) "text" [--author A] [--title T]
//!   track-editor note TRACK reply NID "text" [--author agent] [--edits e1,e2] [--status answered]
//!   track-editor note TRACK resolve NID     (reopen NID too)
//!   track-editor edits TRACK                  the edits file, one line an edit
//!   track-editor profile TRACK [--from S --to S] [--every M] [--against preview|TRACK]   height, bank, grade along the lap
//!   track-editor preview TRACK [--no-edits]   a preview build, its summary, before/after pictures
//!   track-editor lap TRACK [--build current|preview] [--laps N]   robot laps (drive lap, headless)
//!   track-editor sheet TRACK [--every 100] [--size 90] [--from S --to S] ...   crops along the lap, contact sheets
//!   track-editor findings TRACK [--build current|preview] [--json]   suspicious places to look at
//!   track-editor at TRACK S [--offset D] | where TRACK E,N    lap distance <-> grid point
//!   track-editor kerbs TRACK [--build preview] [--from S --to S]   the kerbs, the straightened strip cropped
//!   track-editor section TRACK S [--half 20] [--png OUT]   the cross-section as text, a chart
//!   track-editor trace TRACK --side left|right --from S --to S (--line | --face | --edge) [--write ID]   an edge traced
//!
//! Run from the repository (it finds `data/` upwards from the current
//! directory). The server listens on 127.0.0.1 only. The API is in
//! docs/TRACK_EDITOR.md; the browser UI is the static files in
//! `tools/track-editor/web/` (plain ES modules, no build step), read from
//! disk on every request so an edit shows on reload.

/// `println!` that stops quietly when stdout is a closed pipe (`| head`)
/// rather than panicking: every command prints through it.
macro_rules! outln {
    () => {
        $crate::util::out_line(format_args!(""))
    };
    ($($t:tt)*) => {
        $crate::util::out_line(format_args!($($t)*))
    };
}

mod api;
mod cli;
mod draw;
mod elevation;
mod events;
mod findings;
mod geometry;
mod http;
mod import;
mod jobs;
mod jpeg_enc;
mod mesh;
mod notes;
mod rasters;
mod recipe_merge;
mod render;
mod section;
mod sheet;
mod strip;
mod tiles;
mod trace;
mod util;
mod wizard;
mod workspace;

use std::path::PathBuf;
use std::sync::Arc;
use workspace::Workspace;

/// Default port.
const PORT: u16 = 8417;

fn main() {
    if let Err(e) = run() {
        eprintln!("track-editor: {e}");
        std::process::exit(1);
    }
}

fn run() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        None => return Err(cli::USAGE.into()),
        Some("help" | "-h" | "--help") => {
            outln!("{}", cli::USAGE);
            return Ok(());
        }
        Some(_) => {}
    }
    let ws = Workspace::find()?;
    let web = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("web");
    match args.first().map(String::as_str) {
        Some("serve") => {
            let mut port = PORT;
            let mut web = web;
            let mut it = args[1..].iter();
            while let Some(a) = it.next() {
                match a.as_str() {
                    "--port" => port = it.next().ok_or(cli::USAGE)?.parse().map_err(|e| format!("--port: {e}"))?,
                    "--web" => web = PathBuf::from(it.next().ok_or(cli::USAGE)?),
                    other => return Err(format!("{other}: unexpected; {}", cli::USAGE)),
                }
            }
            let server = Arc::new(api::Server::new(ws, web));
            let (ws2, hub) = (server.ws.clone(), Arc::clone(&server.hub));
            std::thread::spawn(move || events::watch(&ws2, &hub));
            let addr = format!("127.0.0.1:{port}");
            outln!("track-editor: http://{addr}/ (data in {}, UI from {})", server.ws.data.display(), server.web.display());
            http::serve(&addr, move |r| wizard::route(&server, &r).unwrap_or_else(|| server.route(&r))).map_err(|e| format!("{addr}: {e}"))
        }
        Some("build") => import::build(&ws, &args[1..]),
        Some("fetch") => import::fetch(&ws, &args[1..]),
        Some("new") => wizard::cli(&ws, &args[1..]),
        Some("sheet") => sheet::run(api::Server::new(ws, web), &args[1..]),
        Some("findings") => findings::cli(&api::Server::new(ws, web), &args[1..]),
        _ => cli::run(api::Server::new(ws, web), &args),
    }
}
