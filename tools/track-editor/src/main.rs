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
mod recorded;
mod render;
mod report;
mod section;
mod sheet;
mod strip;
mod tiles;
mod trace;
mod util;
mod watch;
mod wizard;
mod workspace;

use std::path::PathBuf;
use std::sync::Arc;
use workspace::Workspace;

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
        Some("report") => report::cli(&api::Server::new(ws, web), &args[1..]),
        Some("watch") => watch::cli(&ws, &args[1..]),
        _ => cli::run(api::Server::new(ws, web), &args),
    }
}
