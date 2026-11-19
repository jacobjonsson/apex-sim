//! track-import: a track file and heightmap from public data (see the
//! library, `lib.rs`, for usage and how it works).

use apex_track::{Material, Track};
use apex_track_import::apply::{self, Outcome};
use apex_track_import::edits::{self, Edits};
use apex_track_import::recipe::{BarrierSource, KerbSource, Recipe, RunoffSource, load_recipe};
use apex_track_import::{barriers, build, cover, decks, diagnostics, far, fetch, geotiff, grid, kerbs, lap, library, osm, photo, pit, provenance, runoff, scenery, stands};

use serde::Serialize;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

const USAGE: &str = "usage: track-import fetch [--dry-run] [--force] [--far] RECIPE | track-import [RECIPE] [--out DIR] [--no-edits] [--edits FILE] [--summary FILE]";

/// A build's options (see `lib.rs`).
#[derive(Debug, Default)]
struct BuildOptions {
    /// The data folder (`data`; the tests run in the crate's folder).
    data: PathBuf,
    recipe: Option<String>,
    /// Write every output here (a preview), leaving `data/` alone.
    out: Option<PathBuf>,
    /// The edits file in place of the recipe's (`edits::path_for`).
    edits: Option<PathBuf>,
    no_edits: bool,
    /// Write the build summary (JSON) here.
    summary: Option<PathBuf>,
}

impl BuildOptions {
    fn parse(args: &[String]) -> Result<Self, String> {
        let mut o = Self { data: PathBuf::from("data"), ..Self::default() };
        let mut it = args.iter();
        while let Some(a) = it.next() {
            let mut value = |name: &str| it.next().cloned().ok_or(format!("{name} needs a value; {USAGE}"));
            match a.as_str() {
                "--out" => o.out = Some(PathBuf::from(value("--out")?)),
                "--edits" => o.edits = Some(PathBuf::from(value("--edits")?)),
                "--summary" => o.summary = Some(PathBuf::from(value("--summary")?)),
                "--no-edits" => o.no_edits = true,
                s if s.starts_with('-') || o.recipe.is_some() => return Err(format!("{s}: unexpected; {USAGE}")),
                s => o.recipe = Some(s.to_string()),
            }
        }
        if o.no_edits && o.edits.is_some() {
            return Err(format!("--edits and --no-edits: one or the other; {USAGE}"));
        }
        Ok(o)
    }
}

/// The build summary (`--summary FILE`), for the track editor: written
/// whether the build succeeds or not.
#[derive(Debug, Default, Serialize)]
struct Summary {
    ok: bool,
    recipe: String,
    /// Where the track file and its companions went.
    output_dir: String,
    track_file: Option<String>,
    /// The edits file read (None: no edits, or `--no-edits`).
    edits_file: Option<String>,
    /// The loaded lap: length [m], stations, asphalt width [min, max] [m].
    length: Option<f64>,
    stations: Option<usize>,
    width: Option<[f64; 2]>,
    /// The track frame's origin on the grid: easting, northing, height [m].
    frame: Option<[f64; 3]>,
    grid_epsg: Option<u32>,
    edits: Vec<Outcome>,
    checks: Vec<CheckLine>,
    report: Vec<String>,
    error: Option<String>,
}

#[derive(Debug, Serialize)]
struct CheckLine {
    status: &'static str,
    text: String,
}


/// The LiDAR intensity tiles in `raw` (`intensity_*.tif`), on the
/// British National Grid (the Environment Agency's).
fn read_intensity(raw: &Path, recipe_path: &str) -> Result<(Vec<geotiff::Raster>, Vec<String>), Box<dyn std::error::Error>> {
    let mut names: Vec<_> = std::fs::read_dir(raw)?
        .filter_map(|e| e.ok().map(|e| e.file_name().to_string_lossy().into_owned()))
        .filter(|n| n.starts_with("intensity_") && n.ends_with(".tif"))
        .collect();
    names.sort();
    if names.is_empty() {
        return Err(format!("{}: no intensity_*.tif tiles (fetch them with: track-import fetch {recipe_path})", raw.display()).into());
    }
    let (mut tiles, mut years) = (Vec::new(), Vec::new());
    for name in &names {
        // intensity_<tile>_<survey year>.tif (as fetch names them).
        match name.trim_end_matches(".tif").rsplit_once('_').map(|(_, y)| y) {
            Some(y) if y.len() == 4 && y.bytes().all(|b| b.is_ascii_digit()) => years.push(y.to_string()),
            _ => return Err(format!("{name}: expected intensity_<tile>_<year>.tif (fetch it with: track-import fetch {recipe_path})").into()),
        }
        let r = geotiff::Raster::read(&std::fs::read(raw.join(name))?).map_err(|e| format!("{name}: {e}"))?;
        if r.epsg.is_some_and(|e| e != 27700) {
            return Err(format!("{name}: expected British National Grid (EPSG:27700), found {:?}", r.epsg).into());
        }
        println!("intensity: {name}, {} x {} at {} m", r.cols, r.rows, r.pixel.0);
        tiles.push(r);
    }
    Ok((tiles, years))
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let data = Path::new("data");
    if args.first().map(String::as_str) == Some("fetch") {
        let mut opts = fetch::Options::default();
        let mut recipe_path = None;
        for a in &args[1..] {
            match a.as_str() {
                "--dry-run" => opts.dry_run = true,
                "--force" => opts.force = true,
                "--far" => opts.far_only = true,
                s if s.starts_with('-') || recipe_path.is_some() => return Err(format!("{s}: unexpected; {USAGE}").into()),
                s => recipe_path = Some(s.to_string()),
            }
        }
        let recipe_path = recipe_path.ok_or(USAGE)?;
        let recipe = load_recipe(&recipe_path)?;
        let raw = data.join(&recipe.raw);
        let sources = fetch::Sources {
            bbox: recipe.bbox,
            terrain: recipe.terrain,
            dtm_margin: recipe.dtm_margin.unwrap_or(2.0 * recipe.margin),
            dtm: raw.join(&recipe.dtm),
            outline: raw.join(&recipe.outline),
            edges: raw.join(&recipe.edges),
            dsm: raw.join(&recipe.dsm),
            features: raw.join(&recipe.features),
            intensity: recipe.intensity.then(|| raw.clone()),
            photo: recipe.photo.then(|| raw.join(photo::file_name_for(recipe.terrain))),
            far: recipe.far.as_ref().map(|f| fetch::FarSources {
                terrain: recipe.terrain,
                grid: f.grid,
                cell: f.cell,
                dtm: raw.join(&f.dtm),
                dsm: raw.join(&f.dsm),
                landuse: raw.join(&f.landuse),
                built: raw.join(&f.built),
            }),
        };
        return fetch::run(&sources, data, opts);
    }
    let opts = BuildOptions::parse(&args)?;
    let mut summary = Summary::default();
    let result = build_track(&opts, &mut summary);
    summary.ok = result.is_ok();
    summary.error = result.as_ref().err().map(ToString::to_string);
    if let Some(path) = &opts.summary {
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir)?;
        }
        std::fs::write(path, serde_json::to_string_pretty(&summary)? + "\n")?;
        println!("summary: {}", path.display());
    }
    result
}

/// The build (see `lib.rs`), noting what it finds in `sum` as it goes.
fn build_track(opts: &BuildOptions, sum: &mut Summary) -> Result<(), Box<dyn std::error::Error>> {
    let data = opts.data.as_path();
    let recipe_path = opts.recipe.clone().unwrap_or_else(|| "data/tracks/import/zandvoort.toml".into());
    sum.recipe.clone_from(&recipe_path);
    let mut recipe = load_recipe(&recipe_path)?;
    // The hand edits (APE-413): the recipe's edits file unless told
    // otherwise; one named with --edits must be there.
    let edits_path = match (&opts.edits, opts.no_edits) {
        (_, true) => None,
        (Some(p), false) if !p.exists() => return Err(format!("--edits {}: no such file", p.display()).into()),
        (Some(p), false) => Some(p.clone()),
        (None, false) => Some(edits::path_for(Path::new(&recipe_path))),
    };
    let edits = match &edits_path {
        Some(p) => Edits::load(p)?,
        None => Edits::default(),
    };
    if !edits.is_empty() {
        sum.edits_file = edits_path.as_ref().map(|p| p.display().to_string().replace('\\', "/"));
        println!("edits: {}", edits_path.as_ref().map_or(String::new(), |p| p.display().to_string()));
    }
    // Every generated file says where it comes from.
    let source = match &sum.edits_file {
        Some(file) => format!("{recipe_path}{EDITS_JOIN}{}", file.replace('\\', "/")),
        None => recipe_path.clone(),
    };
    let preview = opts.out.is_some();
    let raw = data.join(&recipe.raw);
    let read = |name: &str| {
        std::fs::read(raw.join(name)).map_err(|e| format!("{}: {e} (fetch it with: track-import fetch {recipe_path})", raw.join(name).display()))
    };

    let grid = recipe.terrain.grid();
    let datum = recipe.terrain.datum();
    let mut dtm = geotiff::Raster::read(&read(&recipe.dtm)?)?;
    if !dtm.epsg.is_some_and(|e| grid.is_epsg(e)) {
        return Err(format!("{}: expected {}, found EPSG {:?}", raw.join(&recipe.dtm).display(), grid.name(), dtm.epsg).into());
    }
    println!(
        "terrain: {} x {} at {} m, grid ({:.0}, {:.0}) .. ({:.0}, {:.0})",
        dtm.cols,
        dtm.rows,
        dtm.pixel.0,
        dtm.origin.0,
        dtm.origin.1 - dtm.rows as f64 * dtm.pixel.1,
        dtm.origin.0 + dtm.cols as f64 * dtm.pixel.0,
        dtm.origin.1
    );
    let to_grid = |&(lat, lon): &(f64, f64)| grid.to_grid(lat, lon);
    let ways = osm::parse(&String::from_utf8_lossy(&read(&recipe.outline)?))?;
    let FoundLap { points: lap, lines: mut lap_lines, start, ways: lap_ways } = find_lap(&recipe, &ways)?;
    // The pit lane's width and centreline drawn by hand (the edits'
    // [pit_lane]) in place of the recipe's and OpenStreetMap's.
    let pit_drawn: Option<Vec<(f64, f64)>> = edits.pit_lane.as_ref().and_then(|p| p.points.as_ref()).map(|ps| ps.iter().map(|g| (g[0], g[1])).collect());
    if let Some(w) = edits.pit_lane.as_ref().and_then(|p| p.width) {
        recipe.pit_lane.width = Some(w);
    }
    let found_pit = match &pit_drawn {
        Some(ps) => Some(pit::Found { ways: Vec::new(), points: Vec::new(), lines: vec![format!("pit lane: drawn by hand ({} points, the edits file)", ps.len())] }),
        None if recipe.pit_lane.none => None,
        None => pit::find(&ways, &lap_ways, recipe.pit_lane.ways.as_deref())?,
    };
    match &found_pit {
        Some(p) => lap_lines.extend(p.lines.iter().cloned()),
        None if recipe.pit_lane.none => lap_lines.push("pit lane: left out (the recipe's [pit_lane] none)".into()),
        None => lap_lines.push("pit lane: none found (no pit-lane raceway ways from the lap back to it)".into()),
    }
    for l in &lap_lines {
        println!("{l}");
    }
    let [s, w, n, e] = recipe.bbox;
    let outside = lap.iter().filter(|&&(lat, lon)| !(s..=n).contains(&lat) || !(w..=e).contains(&lon)).count();
    if outside > 0 {
        println!("warning: {outside} outline points lie outside the recipe's bbox; its edges and terrain may be cut off");
    }
    // Stretches of centreline drawn by hand, spliced in before the outline
    // is resampled and smoothed.
    let outline = apply::centrelines(lap.iter().map(to_grid).collect(), &edits, &mut sum.edits);
    let edge_ways = osm::parse(&String::from_utf8_lossy(&read(&recipe.edges)?))?;
    let grass_ways: Vec<&osm::Way> = edge_ways.iter().filter(|w| w.tag("landuse") == Some("grass")).collect();
    let edges: Vec<_> = grass_ways
        .iter()
        .flat_map(|w| {
            let g: Vec<(f64, f64)> = w.points.iter().map(to_grid).collect();
            (1..g.len()).map(move |i| (g[i - 1], g[i]))
        })
        .collect();
    let grass: Vec<Vec<(f64, f64)>> =
        grass_ways.iter().filter(|w| w.points.len() > 3 && w.points.first() == w.points.last()).map(|w| w.points.iter().map(to_grid).collect()).collect();
    println!("outline: {} points; edges: {} segments of mapped grass", outline.len(), edges.len());

    // Bridge decks the lap crosses, missing from the ground model (APE-417).
    let deck_lines = if recipe.bridges { decks::bridge(&mut dtm, &geotiff::Raster::read(&read(&recipe.dsm)?)?, &outline) } else { Vec::new() };
    let (intensity, intensity_years) = if recipe.intensity { read_intensity(&raw, &recipe_path)? } else { (Vec::new(), Vec::new()) };
    let photo = if recipe.photo { Some(photo::read(&raw, recipe.terrain, &recipe_path)?) } else { None };
    let photo_band: Vec<geotiff::Raster> = photo.iter().map(|p| p.band(photo::Service::of(recipe.terrain).asphaltness())).collect();
    if let Some(p) = &photo {
        println!("photo: {}, {} x {} at {} m", photo::file_name_for(recipe.terrain), p.cols, p.rows, p.pixel);
    }
    let edge_source = if recipe.photo {
        build::EdgeSource { rasters: &photo_band, tuning: photo::tuning(recipe.terrain), what: "the aerial photo" }
    } else {
        build::EdgeSource { rasters: &intensity, tuning: build::EdgeTuning::LIDAR, what: "LiDAR intensity" }
    };
    let (forced_edges, edge_ids) = apply::forced_edges(&edits, &mut sum.edits);
    let start_point = edits.start.as_ref().map_or_else(|| to_grid(&start), |e| (e.at[0], e.at[1]));
    let elevation = apply::elevation_edits(&edits, &mut sum.edits);
    let settings = build::Settings { start: start_point, margin: recipe.margin, cell: recipe.cell, width: recipe.width, despike: recipe.despike, forced_edges, elevation };
    let mut built = build::build(&outline, &edges, &edge_source, &dtm, &settings)?;
    built.report.splice(0..0, deck_lines);
    apply::edge_outcomes(&edits, &edge_ids, &built.forced_edges_set, &mut sum.edits);
    apply::elevation_outcomes(&built.elevation, &mut sum.edits);
    if edits.start.is_some() {
        sum.edits.push(Outcome::new("start", "start", apply::Status::Applied, format!("the start/finish line at the station {:.1} m from its point", built.start_miss)));
    }
    sum.frame = Some([built.origin.0, built.origin.1, built.origin.2]);
    sum.grid_epsg = Some(grid.epsg());
    let pit_lane = match &found_pit {
        Some(found) => {
            let points: Vec<(f64, f64)> = pit_drawn.clone().unwrap_or_else(|| found.points.iter().map(to_grid).collect());
            // The mapped buildings (the garages), which it keeps clear of.
            let buildings: Vec<Vec<(f64, f64)>> = match std::fs::read(raw.join(&recipe.features)) {
                Ok(b) => osm::parse(&String::from_utf8_lossy(&b))?
                    .iter()
                    .filter(|w| w.tag("building").is_some() && w.points.len() >= 4)
                    .map(|w| w.points.iter().map(to_grid).collect())
                    .collect(),
                Err(_) => Vec::new(),
            };
            let lane = pit::build(&points, &dtm, &edge_source, &pit::Lap { stations: &built.stations, lift: &built.lift }, built.origin, recipe.pit_lane.width, &buildings);
            let lane = match lane {
                Ok(l) => l,
                Err(e) => {
                    if let Some(pe) = &edits.pit_lane {
                        let what = if pe.points.is_some() { "the lane drawn by hand" } else { "the lane with its width" };
                        sum.edits.push(Outcome::new("pit_lane", "pit_lane", apply::Status::Failed, format!("{what} did not build: {e}")));
                    }
                    return Err(e.into());
                }
            };
            built.report.extend(lane.report.iter().cloned());
            Some(lane)
        }
        None => None,
    };
    if let Some(pe) = &edits.pit_lane {
        let mut what = Vec::new();
        if let Some(w) = pe.width {
            what.push(format!("width {w:.2} m"));
        }
        if let Some(ps) = &pe.points {
            what.push(format!("centreline of {} points in place of OpenStreetMap's", ps.len()));
        }
        let (status, message) = match &pit_lane {
            Some(l) => (apply::Status::Applied, format!("{}; built {} m, {:.1} m wide", what.join(", "), l.centre.len(), l.width)),
            None => (apply::Status::Failed, "no pit lane to apply it to (give it points)".to_string()),
        };
        sum.edits.push(Outcome::new("pit_lane", "pit_lane", status, message));
    }
    for line in &built.report {
        println!("  {line}");
    }

    // Where the outputs go: beside the recipe's output in data/, or all in
    // the --out folder (a preview), with the diagnostics.
    let recipe_out = data.join(&recipe.output);
    let stem = recipe_out.file_name().and_then(|s| s.to_str()).ok_or("bad output name")?.to_string();
    let (out, load_root, dir) = match &opts.out {
        Some(d) => (d.join(&stem), d.clone(), d.join("diagnostics")),
        None => (recipe_out.clone(), data.to_path_buf(), Path::new("out").join("track-import").join(&stem)),
    };
    let out_dir = out.parent().unwrap_or(Path::new(".")).to_path_buf();
    sum.output_dir = out_dir.display().to_string().replace('\\', "/");
    let height_name = format!("{stem}.height");
    let toml_path = out.with_extension("toml");
    std::fs::create_dir_all(&out_dir)?;
    sum.track_file = Some(toml_path.display().to_string().replace('\\', "/"));
    std::fs::write(out.with_extension("height"), built.heightmap.bytes())?;
    let pit_pair = found_pit.as_ref().zip(pit_lane.as_ref());
    let mut hand_runoff = runoff_toml(&recipe.runoff);
    std::fs::write(&toml_path, track_file(&recipe, &source, &built, &height_name, pit_pair, &[], &hand_runoff))?;
    println!("wrote {} ({} points) and {height_name}", toml_path.display(), built.knots.len());

    // Check: load it as the sim will.
    let rel = toml_path.strip_prefix(&load_root)?.to_string_lossy().replace('\\', "/");
    let mut loaded = Track::load(&load_root, &rel).map_err(|e| e.to_string());

    // Kerbs measured in the photo (APE-354): the track file again with
    // them, loaded again.
    let mut kerb_list = Vec::new();
    let diag_dir = dir.clone();
    let names: Vec<(String, Vec<(f64, f64)>)> = lap_ways
        .iter()
        .filter_map(|id| ways.iter().find(|w| w.id == *id))
        .filter_map(|w| w.tag("name").map(|n| (n.to_string(), w.points.iter().map(to_grid).collect())))
        .collect();
    let origin = (built.origin.0, built.origin.1);
    let kerb_edits = edits.kerbs.iter().any(|e| e.enabled);
    let runoff_edits = edits.runoff.iter().any(|e| e.enabled);
    if recipe.kerbs == KerbSource::Photo {
        let (Ok(track), Some(p)) = (&loaded, &photo) else { return Err("kerbs = \"photo\": the track did not load, or there is no photo".into()) };
        let mut measured = kerbs::measure_with(track, p, origin, &names, photo::Service::of(recipe.terrain).kerb_levels());
        // The hand edits over the stretches they name.
        apply::kerbs(&mut measured.kerbs, &edits.kerbs, track, origin, &mut sum.edits);
        let rule = track.kerbs().to_vec();
        for line in &measured.report {
            println!("  {line}");
        }
        built.report.extend(measured.report.iter().cloned());
        std::fs::create_dir_all(&diag_dir)?;
        let (w, h, rgb) = kerbs::straightened(track, p, origin, &rule, &measured);
        std::fs::write(diag_dir.join("kerbs.png"), diagnostics::png(w, h, &rgb))?;
        std::fs::write(diag_dir.join("kerbs.txt"), kerbs::text(&measured, &rule, track.length() / rule.len() as f64))?;
        std::fs::write(&toml_path, track_file(&recipe, &source, &built, &height_name, pit_pair, &measured.kerbs, &hand_runoff))?;
        println!("wrote {} again with {} kerbs (kerbs.png and kerbs.txt in {})", toml_path.display(), measured.kerbs.len(), diag_dir.display());
        loaded = Track::load(&load_root, &rel).map_err(|e| e.to_string());
        kerb_list = measured.kerbs;
    } else if kerb_edits {
        // Kerbs by the track's curvature rule: listed, so the edits can
        // change them; the track file again with the list.
        let track = loaded.as_ref().map_err(|e| format!("kerb edits: the track did not load: {e}"))?;
        let mut list = apply::curvature_kerbs(track.kerbs(), track.length());
        apply::kerbs(&mut list, &edits.kerbs, track, origin, &mut sum.edits);
        std::fs::write(&toml_path, track_file(&recipe, &source, &built, &height_name, pit_pair, &list, &hand_runoff))?;
        println!("wrote {} again with {} kerbs (the curvature rule's, edited by hand)", toml_path.display(), list.len());
        loaded = Track::load(&load_root, &rel).map_err(|e| e.to_string());
        kerb_list = list;
    } else {
        sum.edits.extend(edits.kerbs.iter().map(|e| Outcome::new(&e.id, "kerb", apply::Status::Skipped, "disabled (enabled = false)")));
    }

    // Run-off placed by hand in the recipe, edited by hand too: the track
    // file again with the edited zones.
    if recipe.runoff_zones == RunoffSource::Recipe && runoff_edits {
        let track = loaded.as_ref().map_err(|e| format!("run-off edits: the track did not load: {e}"))?;
        let zones = apply::runoff_definitions(&recipe.runoff, &edits.runoff, track, origin, &mut sum.edits);
        hand_runoff = runoff_toml(&zones);
        std::fs::write(&toml_path, track_file(&recipe, &source, &built, &height_name, pit_pair, &kerb_list, &hand_runoff))?;
        println!("wrote {} again with {} run-off zones (the recipe's, edited by hand)", toml_path.display(), zones.len());
        loaded = Track::load(&load_root, &rel).map_err(|e| e.to_string());
    } else if recipe.runoff_zones == RunoffSource::Recipe {
        sum.edits.extend(edits.runoff.iter().map(|e| Outcome::new(&e.id, "runoff", apply::Status::Skipped, "disabled (enabled = false)")));
    }

    // Run-off measured in the photo (APE-356), beyond the kerbs: the track
    // file again with its zones, loaded again.
    if recipe.runoff_zones == RunoffSource::Photo {
        let (Ok(track), Some(p)) = (&loaded, &photo) else { return Err("runoff_zones = \"photo\": the track did not load, or there is no photo".into()) };
        // The barriers that bound it, and OpenStreetMap's sand areas (in the
        // far land's land use, where fetched) to check it against.
        let barriers: Vec<(String, Vec<(f64, f64)>)> = match std::fs::read(raw.join(&recipe.features)) {
            Ok(b) => osm::parse(&String::from_utf8_lossy(&b))?.iter().filter_map(|w| w.tag("barrier").map(|t| (t.to_string(), w.points.iter().map(to_grid).collect()))).collect(),
            Err(_) => Vec::new(),
        };
        let sand: Vec<Vec<(f64, f64)>> = match recipe.far.as_ref().map(|f| std::fs::read(raw.join(&f.landuse))) {
            Some(Ok(b)) => osm::parse(&String::from_utf8_lossy(&b))?
                .iter()
                .filter(|w| w.tag("natural") == Some("sand") && w.points.len() > 3 && w.points.first() == w.points.last())
                .map(|w| w.points.iter().map(to_grid).collect())
                .collect(),
            _ => Vec::new(),
        };
        let inputs = runoff::Inputs { track, photo: p, origin, names: &names, barriers: &barriers, sand: &sand };
        let mut measured = runoff::measure(&inputs);
        // The hand edits over the stretches they name.
        apply::runoff_zones(&mut measured.zones, &edits.runoff, track, origin, &mut sum.edits);
        std::fs::write(&toml_path, track_file(&recipe, &source, &built, &height_name, pit_pair, &kerb_list, &runoff::toml(&measured.zones)))?;
        loaded = Track::load(&load_root, &rel).map_err(|e| e.to_string());
        let track = loaded.as_ref().map_err(|e| format!("the track with its run-off: {e}"))?;
        for line in &measured.report {
            println!("  {line}");
        }
        built.report.extend(measured.report.iter().cloned());
        std::fs::create_dir_all(&diag_dir)?;
        let (w, h, rgb) = runoff::straightened(track, p, origin, &measured);
        std::fs::write(diag_dir.join("runoff.png"), diagnostics::png(w, h, &rgb))?;
        std::fs::write(diag_dir.join("runoff.txt"), runoff::text(&measured, track))?;
        println!("wrote {} again with {} run-off zones (runoff.png and runoff.txt in {})", toml_path.display(), measured.zones.len(), diag_dir.display());
    }
    // The banked corners' cross-sections against the LiDAR (APE-358).
    if let Ok(track) = &loaded {
        let corners = build::banked_corners(track, &dtm, (built.origin.0, built.origin.1), &names, &built.stations);
        for line in &corners {
            println!("  {line}");
        }
        built.report.extend(corners);
        // The edits file's corner names: where they fall, for the report.
        apply::corners(&edits.corners, track, origin, &mut sum.edits);
    }
    let mut kerb_lines = loaded.as_ref().map_or_else(|_| Vec::new(), |track| kerb_outlines(track, (built.origin.0, built.origin.1)));
    if let Ok(track) = &loaded {
        kerb_lines.extend(runoff::outlines(track, (built.origin.0, built.origin.1)));
    }
    let facts = loaded.as_ref().map_err(Clone::clone).map(|track| {
        let (lo, hi) = track.edge_offset_range();
        let reach = hi + track.widest_kerb_strip();
        let asphalt_overlaps = track.close_approaches(2.0 * hi);
        let kerb_overlaps = if asphalt_overlaps.is_empty() { track.close_approaches(2.0 * reach) } else { Vec::new() };
        let centre_off_mesh = track
            .stations()
            .iter()
            .filter(|st| {
                let mut p = st.centre;
                p.z += 0.5;
                !matches!(track.material_at(p), Material::Asphalt | Material::Line)
            })
            .count();
        let z_min = track.stations().iter().map(|st| st.centre.z - st.half_width * st.bank.sin().abs()).fold(f64::MAX, f64::min);
        println!(
            "loaded: {:.0} m lap, {} stations, asphalt {:.1} .. {:.1} m wide{}",
            track.length(),
            track.stations().len(),
            2.0 * lo,
            2.0 * hi,
            if kerb_overlaps.is_empty() { String::new() } else { format!("; kerbs of separate parts overlap at {kerb_overlaps:.0?}") }
        );
        // The pit lane's centreline is asphalt from end to end.
        let pit = track.pit_lane().map(|p| {
            let off = p.stations().iter().filter(|ps| !matches!(track.material_at(apex_core::math::Vec3::new(ps.centre.x, ps.centre.y, 1e6)), Material::Asphalt | Material::Line)).count();
            (p.length(), off)
        });
        diagnostics::TrackFacts { length: track.length(), stations: track.stations().len(), width: (2.0 * lo, 2.0 * hi), asphalt_overlaps, kerb_overlaps, centre_off_mesh, z_min, pit }
    });

    // The far land (APE-130): built when its inputs are here; named in the
    // scenery file when its file is there (built now or before). A preview
    // does not build it: it copies data/'s, if there is one.
    let far_ref = match &recipe.far {
        Some(f) if preview => {
            let far_data = data.join(&f.output);
            let far_name = format!("{}.far", far_data.file_name().and_then(|s| s.to_str()).ok_or("bad far output name")?);
            let mut copied = true;
            for name in [far_name.clone(), format!("{far_name}.toml")] {
                match std::fs::copy(far_data.with_file_name(&name), out_dir.join(&name)) {
                    Ok(_) => {}
                    Err(_) => copied = false,
                }
            }
            if copied {
                println!("far land: not built for a preview; {far_name} copied from {}", far_data.parent().unwrap_or(data).display());
            } else {
                println!("far land: not built for a preview, and none in {} to copy", far_data.parent().unwrap_or(data).display());
            }
            copied.then(|| format!("{far_name}.toml"))
        }
        Some(f) => {
            let far_out = data.join(&f.output);
            let far_name = format!("{}.far", far_out.file_name().and_then(|s| s.to_str()).ok_or("bad far output name")?);
            if far_out.parent() != out.parent() {
                return Err(format!("[far] output {} must be beside the track file {}", f.output, recipe.output).into());
            }
            // From one surface model (Copernicus GLO-30, APE-418): one grid
            // for both.
            let surface_only = recipe.terrain.far_surface_only();
            let fdsm_file = if surface_only { &f.dtm } else { &f.dsm };
            match (std::fs::read(raw.join(&f.dtm)), std::fs::read(raw.join(fdsm_file)), std::fs::read(raw.join(&f.landuse))) {
                (Ok(fdtm), Ok(fdsm), Ok(landuse)) => {
                    let fdtm = geotiff::Raster::read(&fdtm).map_err(|e| format!("{}: {e}", f.dtm))?;
                    let fdsm = geotiff::Raster::read(&fdsm).map_err(|e| format!("{}: {e}", f.dsm))?;
                    if !fdtm.epsg.is_some_and(|e| grid.is_epsg(e)) || !fdsm.epsg.is_some_and(|e| grid.is_epsg(e)) {
                        return Err(format!("{} and {}: expected {}, found EPSG {:?} and {:?}", f.dtm, f.dsm, grid.name(), fdtm.epsg, fdsm.epsg).into());
                    }
                    let text = String::from_utf8_lossy(&landuse);
                    let (ways, relations) = (osm::parse(&text)?, osm::parse_relations(&text)?);
                    // The villages and roads (APE-154), when fetched.
                    let built_ways = match std::fs::read(raw.join(&f.built)) {
                        Ok(b) => osm::parse(&String::from_utf8_lossy(&b))?,
                        Err(_) => {
                            println!("far land: no buildings or roads, {} is missing (fetch with: track-import fetch --far {recipe_path})", f.built);
                            Vec::new()
                        }
                    };
                    // The track's LiDAR surface, for the woods' canopy where
                    // the far surface model sees through them (APE-427).
                    let near_dsm = if surface_only && !recipe.terrain.by_ranges() && !recipe.dsm.is_empty() {
                        std::fs::read(raw.join(&recipe.dsm)).ok().and_then(|b| geotiff::Raster::read(&b).ok())
                    } else {
                        None
                    };
                    let inputs = far::Inputs {
                        dtm: &fdtm,
                        dsm: &fdsm,
                        ways: &ways,
                        relations: &relations,
                        built: &built_ways,
                        grid: f.grid,
                        to_grid: &to_grid,
                        outline: &outline,
                        unmapped: f.unmapped.clone(),
                        sea: f.sea,
                        // Measured against the track's own LiDAR ground,
                        // unless that is the same surface model.
                        surface: surface_only.then_some(far::SurfaceModel { near: (!recipe.terrain.by_ranges()).then_some(&dtm), near_surface: near_dsm.as_ref() }),
                    };
                    let fb = far::build(&inputs)?;
                    for line in &fb.report {
                        println!("  {line}");
                    }
                    let mut header = vec![format!("The far land round {}, built from public data for apex-sim (APE-130).", recipe.library.as_ref().map_or(recipe.name.as_str(), |l| l.name.as_str())), String::new()];
                    header.extend(recipe.terrain.far_credit());
                    header.extend(fb.notes.iter().cloned());
                    header.extend([
                        "Land use, woods, hedges, building footprints and roads: (c) OpenStreetMap contributors, https://www.openstreetmap.org/copyright".into(),
                        "  This file and its samples are derived from OpenStreetMap data and are available".into(),
                        "  under the Open Database License 1.0: https://opendatacommons.org/licenses/odbl/1-0/".into(),
                        String::new(),
                        "Generated by track-import from the [far] table of the recipes in data/tracks/import/ that name it; edit those, not this file.".into(),
                        format!("Frame: {} (x east, y north) and heights above {datum};", grid.name()),
                        "each track's scenery file says where its own frame is ([far] frame).".into(),
                    ]);
                    std::fs::write(far_out.with_file_name(&far_name), far::bytes(&fb))?;
                    std::fs::write(far_out.with_file_name(format!("{far_name}.toml")), far::file_text(&fb, &header, &far_name))?;
                    std::fs::create_dir_all(&dir)?;
                    let (w, hh, rgb) = &fb.image;
                    std::fs::write(dir.join("far.png"), diagnostics::png(*w, *hh, rgb))?;
                    std::fs::write(dir.join("far.txt"), fb.report.join("\n") + "\n")?;
                    println!("wrote {far_name}.toml and {far_name} (far.png and far.txt in {})", dir.display());
                }
                _ => println!("far land: not built, its inputs are missing (fetch with: track-import fetch --far {recipe_path})"),
            }
            far_out.with_file_name(format!("{far_name}.toml")).exists().then(|| format!("{far_name}.toml"))
        }
        None => None,
    };

    // The scenery: trees and building heights from the LiDAR surface,
    // barriers and footprints from OpenStreetMap.
    let scenery_name = format!("{stem}.scenery.toml");
    match (&loaded, std::fs::read(raw.join(&recipe.dsm)), std::fs::read(raw.join(&recipe.features))) {
        (Ok(track), Ok(dsm), Ok(features)) => {
            let dsm = geotiff::Raster::read(&dsm).map_err(|e| format!("{}: {e}", recipe.dsm))?;
            if !dsm.epsg.is_some_and(|e| grid.is_epsg(e)) {
                return Err(format!("{}: expected {}, found EPSG {:?}", recipe.dsm, grid.name(), dsm.epsg).into());
            }
            let features = osm::parse(&String::from_utf8_lossy(&features))?;
            let h = &built.heightmap;
            let extent = [h.origin.0, h.origin.1, h.origin.0 + (h.cols - 1) as f64 * h.cell, h.origin.1 + (h.rows - 1) as f64 * h.cell];
            let barrier_inputs = barriers::Inputs { dtm: &dtm, dsm: &dsm, features: &features, origin: (built.origin.0, built.origin.1), track, to_grid: &to_grid };
            let measured_barriers = recipe.barriers == BarrierSource::Measured;
            let mut measured = barriers::measure(&barrier_inputs, measured_barriers);
            // Barriers added or deleted by hand.
            apply::barriers(&mut measured, &edits.barriers, track, origin, &mut sum.edits);
            let inputs = scenery::Inputs { dtm: &dtm, dsm: &dsm, features: &features, origin: (built.origin.0, built.origin.1), extent, track, to_grid: &to_grid, barriers: &measured };
            let mut sc = scenery::build(&inputs);
            for line in &sc.report {
                println!("  {line}");
            }
            // Grandstands and paddock buildings traced on the photo
            // (APE-359), in place of the buildings they cover.
            let stand_inputs = stands::Inputs { dtm: &dtm, dsm: &dsm, photo: photo.as_ref(), origin: (built.origin.0, built.origin.1), track };
            let mut stand_defs = recipe.stand.clone();
            apply::stands(&mut stand_defs, &edits.stands, &mut sum.edits);
            let traced = stands::measure(&stand_inputs, &stand_defs);
            let (keep, replaced) = stands::replaced(&traced, &sc.buildings);
            let mapped_stands: Vec<(String, f64, f64)> = sc
                .buildings
                .iter()
                .filter(|b| b.kind == apex_track::scenery::BuildingKind::Grandstand)
                .map(|b| (b.note.clone().unwrap_or_default(), b.height, apex_track::scenery::polygon_area(&b.footprint)))
                .collect();
            let all = std::mem::take(&mut sc.buildings);
            sc.buildings = keep.iter().map(|&k| all[k].clone()).collect();
            for (s, r) in traced.iter().zip(&replaced) {
                let mut b = s.building.clone();
                let from = match s.source {
                    stands::Source::Dsm => format!("in the surface model, {:.1} m", b.height),
                    stands::Source::Recipe => format!("not in the surface model (put up for the race): {:.1} m [est]", b.height),
                    stands::Source::Rake => format!("not in the surface model (put up for the race): {:.1} m from its depth and rake [est]", b.height),
                };
                let gone = if r.is_empty() { String::new() } else { format!("; in place of {} mapped building(s)", r.len()) };
                b.note = Some(format!("{} (traced on the 2024 photo): {from}{gone}", s.name));
                sc.buildings.push(b);
            }
            if !stand_defs.is_empty() {
                println!(
                    "  stands: {} traced on the photo ({} grandstands, {} in the surface model), in place of {} buildings",
                    traced.len(),
                    traced.iter().filter(|s| s.building.kind == apex_track::scenery::BuildingKind::Grandstand).count(),
                    traced.iter().filter(|s| s.source == stands::Source::Dsm).count(),
                    replaced.iter().map(Vec::len).sum::<usize>()
                );
            }
            std::fs::create_dir_all(&dir)?;
            let mut stands_text = stands::text(&traced, &replaced, &mapped_stands);
            if let Some((w, hh, rgb, [x0, y1])) = stands::overview(&stand_inputs, &traced, &sc.buildings) {
                std::fs::write(dir.join("stands.png"), diagnostics::png(w, hh, &rgb))?;
                let _ = writeln!(stands_text, "
stands.png: 0.5 m a pixel, its top-left corner at x {x0:.0}, y {y1:.0} in the track frame (grid every 10 m, every 50 m white).");
            }
            std::fs::write(dir.join("stands.txt"), stands_text)?;
            let surface = recipe.terrain.scenery_credit().ok_or("scenery: the terrain source has no surface model")?;
            let mut header = vec![
                format!("Scenery around {}: trees, buildings and barriers, built from public data for apex-sim.", recipe.name),
                String::new(),
                surface[0].into(),
                surface[1].into(),
                surface[2].into(),
                "Barriers and building footprints: (c) OpenStreetMap contributors, https://www.openstreetmap.org/copyright".into(),
                "  (the barriers checked against the surface model and, where it shows some not mapped, added from it).".into(),
                "  This file is derived from OpenStreetMap data and is available under the".into(),
                "  Open Database License 1.0: https://opendatacommons.org/licenses/odbl/1-0/".into(),
                String::new(),
                "Approximate: trees are the canopy's local maxima, buildings boxes at their roof height.".into(),
                if measured_barriers { "The pits, grandstand, gantry, marshal posts and" } else { "The guard rails along the verges, the pits, grandstand, gantry, marshal posts and" }.into(),
                "braking boards are placed by the sim from the track (apex_track::scenery).".into(),
                String::new(),
            ];
            header.push(generated_by(&source));
            header.push("Frame: the track file's (x east, y north from the start/finish line).".into());
            let mut text = scenery::file_text(&sc, &header, measured_barriers);
            // The ground's cover from the photo (APE-359).
            if let Some(p) = &photo {
                // Beyond the photo, the far land's land use (APE-361).
                let far_land = match &far_ref {
                    Some(file) => Some(
                        apex_track::far::FarLand::load(out.parent().unwrap_or(data), &apex_track::far::FarRef { file: file.clone(), frame: [built.origin.0, built.origin.1, built.origin.2] })
                            .map_err(|e| format!("{file}: {e}"))?,
                    ),
                    None => None,
                };
                let c = cover::measure(p, (built.origin.0, built.origin.1), track, far_land.as_ref(), (h.origin, h.cell, h.cols, h.rows));
                for line in &c.report {
                    println!("  {line}");
                }
                let ground_name = format!("{stem}.ground");
                std::fs::write(out.with_file_name(&ground_name), cover::bytes(&c))?;
                text.push_str(&cover::table(&c, &ground_name));
                std::fs::create_dir_all(&dir)?;
                let (w, hh, rgb) = &c.image;
                std::fs::write(dir.join("cover.png"), diagnostics::png(*w, *hh, rgb))?;
                std::fs::write(dir.join("cover.txt"), c.report.join("\n") + "\n")?;
            }
            if let Some(file) = &far_ref {
                let _ = writeln!(text, "\n# The far land round the track (APE-130), and where this track's frame is on it:");
                let _ = writeln!(text, "# Easting and northing on {}, and height above {datum} [m].", grid.name());
                let _ = writeln!(text, "[far]\nfile = {file:?}\nframe = [{:.3}, {:.3}, {:.3}]", built.origin.0, built.origin.1, built.origin.2);
            }
            std::fs::write(out.with_file_name(&scenery_name), text)?;
            std::fs::create_dir_all(&dir)?;
            let (w, hh, rgb) = &sc.image;
            std::fs::write(dir.join("scenery.png"), diagnostics::png(*w, *hh, rgb))?;
            // Check: it loads and places as the sim will.
            let placed = apex_track::Scenery::load(&load_root, &rel, track).map_err(|e| format!("{scenery_name}: {e}"))?;
            // The barriers as the sim builds them (mapped, found and
            // placed; cut off the asphalt), per kind.
            let lengths = barriers::length_by_kind(placed.barriers.iter().map(|b| (b.kind, b.points.windows(2).map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y)).sum::<f64>(), b.solid)));
            let mut table = String::from("\nBarriers in the sim (mapped, found and placed, off the asphalt), length per kind [m]:\n");
            let _ = writeln!(table, "  {:<12} {:>7} {:>7}", "kind", "in all", "solid");
            for (k, all, solid) in &lengths {
                let _ = writeln!(table, "  {:<12} {all:>7.0} {solid:>7.0}", barriers::kind_name(*k));
            }
            println!(
                "  barriers in the sim, solid: {}",
                lengths.iter().filter(|l| l.2 > 0.0).map(|(k, _, s)| format!("{} {s:.0} m", barriers::kind_name(*k))).collect::<Vec<_>>().join(", ")
            );
            std::fs::write(dir.join("barriers.txt"), barriers::text(&measured, &table))?;
            let spots: Vec<(&str, f64, f64, f64)> = recipe.barrier_closeups.iter().map(|(n, s, o, z)| (n.as_str(), *s, *o, *z)).collect();
            if !spots.is_empty() {
                let (w, hh, rgb) = barriers::closeups(&barrier_inputs, photo.as_ref(), &measured, &spots);
                std::fs::write(dir.join("barriers.png"), diagnostics::png(w, hh, &rgb))?;
            }
            println!(
                "wrote {scenery_name}: {} trees, {} buildings, {} grandstands, {} barriers placed in all (scenery.png in {})",
                placed.trees.len(),
                placed.buildings.len(),
                placed.grandstands.len(),
                placed.barriers.len(),
                dir.display()
            );
        }
        (Ok(_), _, _) if recipe.terrain.dsm([0.0; 4]).is_none() => {
            println!("scenery: not built, the terrain source ({:?}) has no surface model", recipe.terrain);
            scenery_not_built(&edits, &mut sum.edits);
        }
        (Ok(_), dsm, features) => {
            let missing: Vec<&str> = [(dsm.is_err(), recipe.dsm.as_str()), (features.is_err(), recipe.features.as_str())].iter().filter(|m| m.0).map(|m| m.1).collect();
            println!("scenery: not built, {} missing (fetch with: track-import fetch {recipe_path})", missing.join(" and "));
            scenery_not_built(&edits, &mut sum.edits);
        }
        (Err(_), _, _) => scenery_not_built(&edits, &mut sum.edits),
    }

    // Each edit's outcome, in the report too.
    if !sum.edits.is_empty() {
        println!("edits ({}):", sum.edits_file.as_deref().unwrap_or("-"));
        for o in &sum.edits {
            println!("  {}", o.line());
            built.report.push(o.line());
        }
    }
    if let Ok(f) = &facts {
        (sum.length, sum.stations, sum.width) = (Some(f.length), Some(f.stations), Some([f.width.0, f.width.1]));
    }

    let inputs = diagnostics::Inputs {
        name: &recipe.name,
        dtm: &dtm,
        datum,
        intensity: &edge_source,
        photo: photo.as_ref(),
        outline: &outline,
        edges: &edges,
        grass: &grass,
        built: &built,
        lap: &lap_lines,
        outside_bbox: outside,
        track: &facts,
        pit: pit_lane.as_ref(),
        pit_wanted: !recipe.pit_lane.none,
        kerbs: &kerb_lines,
    };
    std::fs::create_dir_all(&dir)?;
    let checks = diagnostics::write(&dir, &inputs, &built.report)?;
    std::fs::write(dir.join(provenance::FILE), provenance::csv(&built))?;
    sum.report.clone_from(&built.report);
    println!("checks (diagnostics in {}):", dir.display());
    for (status, line) in &checks {
        println!("  {} {line}", diagnostics::tag(*status));
        let status = match status {
            diagnostics::Status::Ok => "ok",
            diagnostics::Status::Warn => "warn",
            diagnostics::Status::Fail => "fail",
        };
        sum.checks.push(CheckLine { status, text: line.clone() });
    }
    let failed = checks.iter().filter(|(s, _)| *s == diagnostics::Status::Fail).count();
    if failed > 0 {
        return Err(format!("{failed} check(s) failed; see {}", dir.join("report.txt").display()).into());
    }

    // The track's library entry (not for a preview).
    match (&recipe.library, &facts) {
        _ if preview => println!("library: a preview; {} not updated", apex_track::TrackLibrary::FILE),
        (Some(info), Ok(f)) => {
            let path = data.join(apex_track::TrackLibrary::FILE);
            let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
            let entry = library::Entry::new(&stem, &rel, info, f.length, &library::Sources { terrain: recipe.terrain, intensity_years, photo: recipe.photo }, (built.origin.0, built.origin.1));
            let (new_text, change) = library::upsert(&text, &entry)?;
            if change != library::Change::Unchanged {
                std::fs::write(&path, new_text)?;
            }
            let what = match change {
                library::Change::Added => "added (no robot_lap yet: run `drive lap 3 --track ID` and add one)",
                library::Change::Updated => "updated (re-run `drive lap 3` if the lap changed: its robot_lap window is kept)",
                library::Change::Unchanged => "unchanged",
            };
            println!("library: {stem} {what}");
        }
        (None, _) => println!("library: no [library] table in the recipe; {} not updated", apex_track::TrackLibrary::FILE),
        (Some(_), Err(_)) => {}
    }
    Ok(())
}

/// Between the recipe and the edits file in a generated file's source.
const EDITS_JOIN: &str = " and the hand edits in ";

/// The line a generated file says where it comes from with: `source` is
/// the recipe's path, or that and the edits file's.
fn generated_by(source: &str) -> String {
    if source.contains(EDITS_JOIN) {
        format!("Generated by track-import from {source}; edit those, not this file.")
    } else {
        format!("Generated by track-import from {source}; edit the recipe, not this file.")
    }
}

/// The barrier and stand edits when there is no scenery to put them in.
fn scenery_not_built(edits: &Edits, out: &mut Vec<Outcome>) {
    let ids = edits.barriers.iter().map(|e| (e.id.as_str(), e.enabled, "barrier")).chain(edits.stands.iter().map(|e| (e.id.as_str(), e.enabled, "stand")));
    for (id, enabled, kind) in ids {
        out.push(if enabled { Outcome::new(id, kind, apply::Status::Failed, "the scenery was not built") } else { Outcome::new(id, kind, apply::Status::Skipped, "disabled (enabled = false)") });
    }
}

/// The lap's outline (lat, lon), a description of its ways, the start
/// point (lat, lon) and the ways' ids.
#[derive(Debug)]
struct FoundLap {
    points: Vec<(f64, f64)>,
    lines: Vec<String>,
    start: (f64, f64),
    ways: Vec<u64>,
}

/// The lap: from `ways` if the recipe lists them, else found from the
/// start node and the layout hint.
fn find_lap(recipe: &Recipe, ways: &[osm::Way]) -> Result<FoundLap, String> {
    let node_position = |id: u64| {
        ways.iter().find_map(|w| w.nodes.iter().position(|&n| n == id).map(|k| w.points[k])).ok_or(format!("start node {id} is on none of the outline's ways"))
    };
    let start = match (recipe.start, recipe.start_node) {
        (Some([lat, lon]), _) => (lat, lon),
        (None, Some(id)) => node_position(id)?,
        (None, None) => return Err("the recipe needs start_node (or start)".into()),
    };
    let name = |id: u64| ways.iter().find(|w| w.id == id).and_then(|w| w.tag("name")).unwrap_or("unnamed").to_string();
    if let Some(ids) = &recipe.ways {
        let points = osm::chain(ways, ids)?;
        let mut lines = vec![format!("lap: {} ways listed in the recipe", ids.len())];
        lines.extend(ids.iter().map(|&id| format!("  way {id} {}", name(id))));
        return Ok(FoundLap { points, lines, start, ways: ids.clone() });
    }
    let node = recipe.start_node.ok_or("the recipe needs start_node (or ways)")?;
    let lap = lap::find(ways, node, &recipe.layout)?;
    let mut lines = vec![format!("lap: {} ways from start node {node}, {:.0} m (OpenStreetMap)", lap.legs.len(), lap.length)];
    lines.extend(lap.legs.iter().map(|l| format!("  way {} {}{}", l.id, l.name, if l.reversed { " (driven backwards)" } else { "" })));
    lines.push(format!("  ids: [{}]", lap.legs.iter().map(|l| l.id.to_string()).collect::<Vec<_>>().join(", ")));
    if lap.candidates.len() > 1 {
        lines.push(format!("  picked the {:?} of the {} loops the layout hint allows:", recipe.layout.pick, lap.candidates.len()));
        lines.extend(lap.candidates.iter().map(|(len, names)| format!("    {len:.0} m: {names}")));
    }
    Ok(FoundLap { points: lap.points, lines, start, ways: lap.legs.iter().map(|l| l.id).collect() })
}

/// The kerbs' outer edges on the grid (for the overlays), each with its
/// colour: yellow raised, orange flat.
fn kerb_outlines(track: &Track, origin: (f64, f64)) -> Vec<diagnostics::Outline> {
    let st = track.stations();
    let kinds = track.kerb_kinds();
    let n = st.len();
    let mut out = Vec::new();
    for side in 0..2 {
        let sign = if side == 1 { 1.0 } else { -1.0 };
        let Some(start) = (0..n).find(|&i| kinds[i][side].is_none()) else { continue };
        let mut line: Vec<(f64, f64)> = Vec::new();
        let mut kind = None;
        for k in 1..=n {
            let i = (start + k) % n;
            if kinds[i][side] != kind && !line.is_empty() {
                let color = if kind == Some(apex_track::KerbKind::Flat) { [255, 120, 0] } else { [255, 240, 0] };
                out.push((std::mem::take(&mut line), color));
            }
            kind = kinds[i][side];
            if kind.is_some() {
                let s = &st[i];
                let d = sign * (s.half_width + track.kerb_strip(i)[side]) * s.bank.cos();
                line.push((origin.0 + s.centre.x + s.left.x * d, origin.1 + s.centre.y + s.left.y * d));
            }
        }
    }
    out
}

/// The track file. `runoff`: its `[[runoff]]` tables (the recipe's, or
/// measured).
fn track_file(recipe: &Recipe, source: &str, b: &build::Built, height_name: &str, pit: Option<(&pit::Found, &pit::Built)>, kerbs: &[kerbs::Kerb], runoff: &str) -> String {
    let mut t = String::new();
    for line in &recipe.notes {
        let _ = writeln!(t, "# {line}");
    }
    let _ = writeln!(t, "#");
    let _ = writeln!(t, "# {}", generated_by(source));
    let grid = match recipe.terrain.grid() {
        grid::Grid::Osgb => "National Grid".to_string(),
        grid::Grid::Utm(z) => format!("ETRS89 / UTM {z}N"),
        grid::Grid::Rd => "RD New".to_string(),
    };
    let _ = writeln!(
        t,
        "# Frame: x east, y north from the start/finish line at {grid} E {:.1}, N {:.1}; z up from the lowest ground around, {:.2} m above {}.",
        b.origin.0,
        b.origin.1,
        b.origin.2,
        recipe.terrain.datum()
    );
    let _ = writeln!(t, "# Points: [x, y, z, bank_deg, width], every 4 m.\n");
    let _ = writeln!(t, "name = {:?}", recipe.name);
    let _ = writeln!(t, "width = {:.2}", b.width);
    let _ = writeln!(t, "kerb_width = {:.1}", recipe.kerb_width);
    let _ = writeln!(t, "verge_width = {:.1}", recipe.verge_width);
    let _ = writeln!(t, "grid_offset = {:.1}", recipe.grid_offset);
    let _ = writeln!(t, "\npoints = [");
    for k in &b.knots {
        let _ = writeln!(t, "    [{:.2}, {:.2}, {:.3}, {:.2}, {:.2}],", k[0], k[1], k[2], k[3], k[4]);
    }
    let _ = writeln!(t, "]\n");
    if !b.profile.is_empty() {
        let _ = writeln!(t, "# Cross-section profile (APE-358), per point: the asphalt's height above its banked plane [m]");
        let _ = writeln!(t, "# at the right edge, a quarter across, the centreline, three quarters across and the left edge.");
        let _ = writeln!(t, "profile = [");
        // (No "-0.000".)
        let mm = |h: f64| if (h * 1e3).round() == 0.0 { 0.0 } else { h };
        for p in &b.profile {
            let _ = writeln!(t, "    [{:.3}, {:.3}, {:.3}, {:.3}, {:.3}],", mm(p[0]), mm(p[1]), mm(p[2]), mm(p[3]), mm(p[4]));
        }
        let _ = writeln!(t, "]\n");
    }
    let h = &b.heightmap;
    let _ = writeln!(t, "# Measured ground: {} x {} samples, {} m apart, centimetres.", h.cols, h.rows, h.cell);
    let _ = writeln!(t, "[heightmap]");
    let _ = writeln!(t, "file = {height_name:?}");
    let _ = writeln!(t, "origin = [{:.1}, {:.1}]", h.origin.0, h.origin.1);
    let _ = writeln!(t, "cell = {}", h.cell);
    let _ = writeln!(t, "cols = {}", h.cols);
    let _ = writeln!(t, "rows = {}", h.rows);
    let _ = writeln!(t, "scale = {}", build::HEIGHT_SCALE);
    if let Some((found, lane)) = pit {
        let ids: Vec<String> = found.ways.iter().map(u64::to_string).collect();
        if ids.is_empty() {
            let _ = writeln!(t, "\n# The pit lane (APE-100): drawn by hand (the edits file), from the entry on the lap to the exit.");
        } else {
            let _ = writeln!(t, "\n# The pit lane (APE-100): OpenStreetMap way {}, from the entry on the lap to the exit.", ids.join(", "));
        }
        let _ = writeln!(t, "# Width {}; it narrows to fit on the lap's asphalt at either end.", lane.width_source);
        let _ = writeln!(t, "# Points: [x, y, z, width], every 4 m.");
        let _ = writeln!(t, "[pit_lane]");
        let _ = writeln!(t, "width = {:.2}", lane.width);
        let _ = writeln!(t, "points = [");
        for k in &lane.knots {
            let _ = writeln!(t, "    [{:.2}, {:.2}, {:.3}, {:.2}],", k[0], k[1], k[2], k[3]);
        }
        let _ = writeln!(t, "]");
    }
    t.push_str(&kerbs::toml(kerbs));
    t.push_str(runoff);
    t
}

/// The track file's `[[runoff]]` tables for `zones` (nothing for none).
fn runoff_toml(zones: &[apex_track::RunoffDefinition]) -> String {
    let mut t = String::new();
    if zones.is_empty() {
        return t;
    }
    let _ = writeln!(t, "\n# Run-off (APE-296): gravel traps and paved run-off from the recipe, placed by hand");
    let _ = writeln!(t, "# where the real circuit has them (approximate, not surveyed).");
    for z in zones {
        let _ = writeln!(t, "[[runoff]]");
        let _ = writeln!(t, "surface = {:?}", z.surface.name());
        let _ = writeln!(t, "side = {:?}", z.side.name());
        let _ = writeln!(t, "from = {:.1}", z.from);
        let _ = writeln!(t, "to = {:.1}", z.to);
        let _ = writeln!(t, "depth = {:.1}", z.depth);
    }
    t
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A preview build of Zandvoort (needs its raw inputs, data/raw/zandvoort,
    /// else skipped): without edits it writes the committed track file
    /// byte for byte; with the example edits file every edit applies, the
    /// result loads, and Arie Luyendykbocht's outside edge comes in.
    #[test]
    fn zandvoort_previews_with_and_without_edits() {
        if !Path::new("../../data/raw/zandvoort").is_dir() {
            eprintln!("skipped: ../../data/raw/zandvoort is missing (fetch it with track-import fetch)");
            return;
        }
        let tmp = std::env::temp_dir().join(format!("track-import-preview-{}", std::process::id()));
        let opts = |dir: &str, edits: Option<&str>| BuildOptions {
            data: PathBuf::from("../../data"),
            recipe: Some("../../data/tracks/import/zandvoort.toml".into()),
            out: Some(tmp.join(dir)),
            edits: edits.map(PathBuf::from),
            no_edits: edits.is_none(),
            summary: None,
        };
        let mut plain = Summary::default();
        build_track(&opts("plain", None), &mut plain).unwrap();
        assert!(plain.edits.is_empty() && plain.edits_file.is_none());
        // (Its header names the recipe by the path it was given.)
        let committed = std::fs::read_to_string("../../data/tracks/zandvoort.toml").unwrap();
        let preview = std::fs::read_to_string(tmp.join("plain/zandvoort.toml")).unwrap().replace("../../data/tracks/import/", "data/tracks/import/");
        assert!(preview == committed, "a preview without edits differs from data/tracks/zandvoort.toml");
        assert!(tmp.join("plain/zandvoort.far.toml").exists() && tmp.join("plain/diagnostics/report.txt").exists());
        // The provenance (APE-412): a row per 1 m station, under its header.
        let csv = std::fs::read_to_string(tmp.join("plain/diagnostics/stations.csv")).unwrap();
        assert!(csv.starts_with(apex_track_import::provenance::HEADER) && csv.lines().count() > 4000, "{} rows", csv.lines().count());

        let mut edited = Summary::default();
        build_track(&opts("edited", Some("testdata/zandvoort_example.edits.toml")), &mut edited).unwrap();
        for o in &edited.edits {
            let want = if o.id == "s1" { apply::Status::Skipped } else { apply::Status::Applied };
            assert_eq!(o.status, want, "{}", o.line());
        }
        let kinds: Vec<&str> = edited.edits.iter().map(|o| o.kind).collect();
        for k in ["start", "edge", "kerb", "runoff", "barrier", "stand", "pit_lane", "elevation"] {
            assert!(kinds.contains(&k), "no {k} edit in {kinds:?}");
        }
        let track = Track::load(&tmp.join("edited"), "zandvoort.toml").unwrap();
        // The elevation edits (APE-424): z1 raises the road 1.5 m at its
        // point and the ground beside it with it; z2 banks the bend 4 deg.
        // Heights in the datum (the frames' z = 0 may differ).
        let plain_track = Track::load(&tmp.join("plain"), "zandvoort.toml").unwrap();
        let (fp, fe) = (plain.frame.unwrap(), edited.frame.unwrap());
        let station = |t: &Track, f: [f64; 3], g: [f64; 2]| {
            let at = t.locate(apex_core::math::Vec3::new(g[0] - f[0], g[1] - f[1], 0.0), None);
            t.stations()[at.index]
        };
        let ground = |t: &Track, f: [f64; 3], g: [f64; 2]| t.terrain().height(g[0] - f[0], g[1] - f[1]) + f[2];
        let crest = [98083.09, 489336.83];
        let rise = station(&track, fe, crest).centre.z + fe[2] - (station(&plain_track, fp, crest).centre.z + fp[2]);
        assert!((rise - 1.5).abs() < 0.03, "the road rose {rise:.3} m");
        // (The heightmap's origin is written to 0.1 m, so the two builds'
        // grids sit up to 5 cm apart in the sim: a few cm on a dune.)
        let st = station(&plain_track, fp, crest);
        for (off, lo, hi) in [(st.half_width + 1.0, 1.4, 1.58), (st.half_width + 12.0, 0.2, 1.4)] {
            let g = [crest[0] + off * st.left.x, crest[1] + off * st.left.y];
            let up = ground(&track, fe, g) - ground(&plain_track, fp, g);
            assert!((lo..=hi).contains(&up), "the ground {off:.1} m left of the crest rose {up:.3} m");
        }
        // The heightmaps sample by sample (the same grid on RD New, the
        // same lowest ground): changed only round the two edits.
        assert_eq!(fp[2], fe[2]);
        let samples = |dir: &str| -> Vec<i16> { std::fs::read(tmp.join(dir).join("zandvoort.height")).unwrap().chunks(2).map(|b| i16::from_le_bytes([b[0], b[1]])).collect() };
        let (a, b) = (samples("plain"), samples("edited"));
        let hm = plain_track.definition.heightmap.as_ref().unwrap();
        let (e0, n0) = (((fp[0] + hm.origin[0]) / hm.cell).round() * hm.cell, ((fp[1] + hm.origin[1]) / hm.cell).round() * hm.cell);
        let (mut changed, mut top) = (0, 0i16);
        for (k, (x, y)) in a.iter().zip(&b).enumerate() {
            if x == y {
                continue;
            }
            changed += 1;
            top = top.max(y - x);
            let g = [e0 + (k % hm.cols) as f64 * hm.cell, n0 + (k / hm.cols) as f64 * hm.cell];
            let near = [crest, [98053.51, 489142.02]].iter().map(|p| (g[0] - p[0]).hypot(g[1] - p[1])).fold(f64::INFINITY, f64::min);
            assert!(near < 80.0, "ground at E {:.0} N {:.0} changed {} cm, {near:.0} m from the edits", g[0], g[1], y - x);
        }
        assert!(changed > 500 && (148..=152).contains(&top), "{changed} samples changed, at most {top} cm");
        let bank = station(&track, fe, [98053.51, 489142.02]).bank.to_degrees();
        assert!((bank - 4.0).abs() < 0.1, "bank {bank:.2}");
        let text = std::fs::read_to_string(tmp.join("edited/zandvoort.toml")).unwrap();
        assert!(text.contains("by hand") && text.contains("hand edit r1") && text.contains("and the hand edits in"));
        let scenery = std::fs::read_to_string(tmp.join("edited/zandvoort.scenery.toml")).unwrap();
        assert!(scenery.contains("drawn by hand (edit b1)"));
        apex_track::Scenery::load(&tmp.join("edited"), "zandvoort.toml", &track).unwrap();
        // The outside of Arie Luyendykbocht, the edges' middle, against the
        // committed track (the start moved 60 m on: located by position).
        let before = Track::load(Path::new("../../data"), "tracks/zandvoort.toml").unwrap();
        let shift = [edited.frame.unwrap()[0] - plain.frame.unwrap()[0], edited.frame.unwrap()[1] - plain.frame.unwrap()[1]];
        for s in [3680.0, 3770.0] {
            let st = before.stations()[before.station_index(s)];
            let left_edge = st.centre + st.left * (st.half_width * st.bank.cos());
            let p = apex_core::math::Vec3::new(left_edge.x - shift[0], left_edge.y - shift[1], 0.0);
            let at = track.locate(p, None);
            let now = track.stations()[at.index];
            let inside = at.offset - now.half_width * now.bank.cos();
            assert!(inside > 0.7, "s {s}: the old left edge is only {inside:.2} m outside the new one");
        }
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// Zandvoort's edges come from the aerial photo; a recipe may not ask
    /// for the photo where none is served, for both photo and intensity, or
    /// for run-off both measured and placed by hand.
    #[test]
    fn zandvoort_measures_its_edges_in_the_photo() {
        let r = load_recipe("../../data/tracks/import/zandvoort.toml").unwrap();
        assert!(r.photo && !r.intensity && r.terrain.has_photo());
        let dir = std::env::temp_dir().join(format!("track-import-recipe-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let text = std::fs::read_to_string("../../data/tracks/import/zandvoort.toml").unwrap();
        let hand = format!("{text}\n[[runoff]]\nsurface = \"gravel\"\nside = \"left\"\nfrom = 10.0\nto = 20.0\ndepth = 5.0\n");
        for (name, edit) in [("both", text.replace("photo = true", "photo = true\nintensity = true")), ("hand and photo run-off", hand), ("gb", text.replace("terrain = \"ahn4\"", "").replace("bbox = [52.3820, 4.5340, 52.3960, 4.5570]", "bbox = [51.3560, 0.2550, 51.3615, 0.2660]"))] {
            let path = dir.join(format!("{name}.toml"));
            std::fs::write(&path, edit).unwrap();
            assert!(load_recipe(path.to_str().unwrap()).is_err(), "{name}");
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The Zandvoort recipe finds its lap from the start node (placed by
    /// hand), with no hand-listed ways: the shortest lap through its
    /// named corners.
    #[test]
    fn zandvoort_recipe_uses_the_start_node() {
        let r = load_recipe("../../data/tracks/import/zandvoort.toml").unwrap();
        assert_eq!(r.start_node, Some(12_148_116_709));
        assert!(r.ways.is_none() && r.start.is_none());
        assert_eq!(r.layout.via, ["Hugenholtzbocht", "Scheivlak", "Mastersbocht", "Hans Ernst chicane", "Arie Luyendykbocht"]);
        assert_eq!(r.layout.pick, lap::Pick::Shortest);
    }

    /// Run-off zones come out in the track file as they went in, and every
    /// generated track file carries its recipe's zones, or, measured in the
    /// photo (Zandvoort, APE-356), the photo's.
    #[test]
    fn runoff_passes_through_to_the_track_file() {
        #[derive(serde::Deserialize)]
        struct Zones {
            runoff: Vec<apex_track::RunoffDefinition>,
        }
        let zones: Zones = toml::from_str(
            "[[runoff]]\nsurface = \"gravel\"\nside = \"right\"\nfrom = 385.0\nto = 560.0\ndepth = 30.0\n\n\
             [[runoff]]\nsurface = \"asphalt\"\nside = \"left\"\nfrom = 4200.0\nto = 40.0\ndepth = 12.5\n",
        )
        .unwrap();
        let text = runoff_toml(&zones.runoff);
        let back: Zones = toml::from_str(&text).unwrap();
        assert_eq!(back.runoff, zones.runoff);
        for entry in std::fs::read_dir("../../data/tracks/import").unwrap() {
            let path = entry.unwrap().path();
            let r = load_recipe(path.to_str().unwrap()).unwrap();
            let file = std::fs::read_to_string(format!("../../data/{}.toml", r.output)).unwrap().replace("\r\n", "\n");
            if r.runoff_zones == RunoffSource::Photo {
                assert!(r.runoff.is_empty() && file.contains("# Run-off (APE-356)") && file.contains("[[runoff]]"), "{}: no measured run-off in the track file", path.display());
                continue;
            }
            let text = runoff_toml(&r.runoff);
            assert!(file.ends_with(&text), "{}: the track file's run-off is not its recipe's (rebuild it, or copy the recipe's)", path.display());
        }
        assert_eq!(runoff_toml(&[]), "");
    }
}
