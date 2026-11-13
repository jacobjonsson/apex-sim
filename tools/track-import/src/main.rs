//! track-import: a track file and heightmap from public data.
//!
//! Usage:
//!   track-import fetch [--dry-run] [--force] RECIPE   download the inputs
//!   track-import [RECIPE]   build (default data/tracks/import/brands_hatch_indy.toml)
//!
//! The recipe gives the area (`bbox`, WGS84 south, west, north, east), the
//! folder for its raw inputs (`raw`, relative to `data/`, normally under
//! the git-ignored `data/raw/`), the OpenStreetMap ways of the lap in
//! driving order, where the start/finish line is, and options. `fetch`
//! downloads the inputs into `raw` after asking (see `fetch`). The build
//! writes `data/<output>.toml` and `data/<output>.height` and then loads
//! the result with `apex_track` to check it. How each step works: `build`.
//!
//! Inputs it understands:
//! - terrain: a GeoTIFF of one band of uncompressed 32-bit floats on the
//!   British National Grid (EPSG:27700), e.g. the Environment Agency's
//!   LIDAR Composite DTM from its WCS;
//! - outline and edges: Overpass API answers in JSON with `out geom;`.
//!   Edges are the `landuse=grass` ways (the asphalt's mapped border).

mod build;
mod fetch;
mod geotiff;
mod json;
mod osgb;
mod osm;

use apex_track::Track;
use serde::Deserialize;
use std::fmt::Write as _;
use std::path::Path;

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Recipe {
    name: String,
    /// Output path without extension, relative to `data/`.
    output: String,
    /// Area to fetch: [south, west, north, east], WGS84 degrees.
    bbox: [f64; 4],
    /// Folder of the raw inputs, relative to `data/`.
    raw: String,
    /// Input file names inside `raw` (defaults: `dtm_1m.tif`,
    /// `osm_raceway.json`, `osm_grass.json`).
    #[serde(default = "default_dtm")]
    dtm: String,
    #[serde(default = "default_outline")]
    outline: String,
    #[serde(default = "default_edges")]
    edges: String,
    /// Terrain fetched beyond the bbox on each side [m]; default 2 x margin.
    dtm_margin: Option<f64>,
    /// OpenStreetMap way ids of the lap, in driving order.
    ways: Vec<u64>,
    /// Start/finish line: the centreline point nearest this [lat, lon].
    start: [f64; 2],
    /// Passed through to the track file.
    kerb_width: f64,
    verge_width: f64,
    grid_offset: f64,
    /// Ground margin around the track [m] and its sample spacing [m].
    margin: f64,
    cell: f64,
    /// Comment lines for the top of the track file (sources, licences).
    notes: Vec<String>,
}

fn default_dtm() -> String {
    "dtm_1m.tif".into()
}

fn default_outline() -> String {
    "osm_raceway.json".into()
}

fn default_edges() -> String {
    "osm_grass.json".into()
}

const USAGE: &str = "usage: track-import fetch [--dry-run] [--force] RECIPE | track-import [RECIPE]";

fn load_recipe(path: &str) -> Result<Recipe, Box<dyn std::error::Error>> {
    let recipe: Recipe = toml::from_str(&std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?).map_err(|e| format!("{path}: {e}"))?;
    fetch::check_bbox(recipe.bbox).map_err(|e| format!("{path}: {e}"))?;
    Ok(recipe)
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
                s if s.starts_with('-') || recipe_path.is_some() => return Err(format!("{s}: unexpected; {USAGE}").into()),
                s => recipe_path = Some(s.to_string()),
            }
        }
        let recipe_path = recipe_path.ok_or(USAGE)?;
        let recipe = load_recipe(&recipe_path)?;
        let raw = data.join(&recipe.raw);
        let sources = fetch::Sources {
            bbox: recipe.bbox,
            dtm_margin: recipe.dtm_margin.unwrap_or(2.0 * recipe.margin),
            dtm: raw.join(&recipe.dtm),
            outline: raw.join(&recipe.outline),
            edges: raw.join(&recipe.edges),
        };
        return fetch::run(&sources, data, opts);
    }
    if args.len() > 1 || args.first().is_some_and(|a| a.starts_with('-')) {
        return Err(USAGE.into());
    }
    let recipe_path = args.first().cloned().unwrap_or_else(|| "data/tracks/import/brands_hatch_indy.toml".into());
    let recipe = load_recipe(&recipe_path)?;
    let raw = data.join(&recipe.raw);
    let read = |name: &str| {
        std::fs::read(raw.join(name)).map_err(|e| format!("{}: {e} (fetch it with: track-import fetch {recipe_path})", raw.join(name).display()))
    };

    let dtm = geotiff::Raster::read(&read(&recipe.dtm)?)?;
    if dtm.epsg != Some(27700) {
        return Err(format!("{}: expected British National Grid (EPSG:27700), found {:?}", raw.join(&recipe.dtm).display(), dtm.epsg).into());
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
    let to_grid = |&(lat, lon): &(f64, f64)| osgb::wgs84_to_grid(lat, lon);
    let ways = osm::parse(&String::from_utf8_lossy(&read(&recipe.outline)?))?;
    let lap = osm::chain(&ways, &recipe.ways)?;
    let [s, w, n, e] = recipe.bbox;
    let outside = lap.iter().filter(|&&(lat, lon)| !(s..=n).contains(&lat) || !(w..=e).contains(&lon)).count();
    if outside > 0 {
        println!("warning: {outside} outline points lie outside the recipe's bbox; its edges and terrain may be cut off");
    }
    let outline: Vec<(f64, f64)> = lap.iter().map(to_grid).collect();
    let edge_ways = osm::parse(&String::from_utf8_lossy(&read(&recipe.edges)?))?;
    let edges: Vec<_> = edge_ways
        .iter()
        .filter(|w| w.tag("landuse") == Some("grass"))
        .flat_map(|w| {
            let g: Vec<(f64, f64)> = w.points.iter().map(to_grid).collect();
            (1..g.len()).map(move |i| (g[i - 1], g[i]))
        })
        .collect();
    println!("outline: {} ways, {} points; edges: {} segments of mapped grass", recipe.ways.len(), outline.len(), edges.len());

    let settings = build::Settings { start: to_grid(&(recipe.start[0], recipe.start[1])), margin: recipe.margin, cell: recipe.cell };
    let built = build::build(&outline, &edges, &dtm, &settings)?;
    for line in &built.report {
        println!("  {line}");
    }

    let out = data.join(&recipe.output);
    let stem = out.file_name().and_then(|s| s.to_str()).ok_or("bad output name")?.to_string();
    let height_name = format!("{stem}.height");
    let toml_path = out.with_extension("toml");
    if let Some(dir) = toml_path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    std::fs::write(out.with_extension("height"), built.heightmap.bytes())?;
    std::fs::write(&toml_path, track_file(&recipe, &recipe_path, &built, &height_name))?;
    println!("wrote {} ({} points) and {height_name}", toml_path.display(), built.knots.len());

    // Check: load it as the sim will.
    let rel = toml_path.strip_prefix(data)?.to_string_lossy().replace('\\', "/");
    let track = Track::load(data, &rel)?;
    let (lo, hi) = track.edge_offset_range();
    let reach = hi + recipe.kerb_width;
    let crossings = track.close_approaches(2.0 * reach);
    println!(
        "loaded: {:.0} m lap, {} stations, asphalt {:.1} .. {:.1} m wide{}",
        track.length(),
        track.stations().len(),
        2.0 * lo,
        2.0 * hi,
        if crossings.is_empty() { String::new() } else { format!("; kerbs of separate parts overlap at {crossings:.0?}") }
    );
    Ok(())
}

fn track_file(recipe: &Recipe, recipe_path: &str, b: &build::Built, height_name: &str) -> String {
    let mut t = String::new();
    for line in &recipe.notes {
        let _ = writeln!(t, "# {line}");
    }
    let _ = writeln!(t, "#");
    let _ = writeln!(t, "# Generated by track-import from {recipe_path}; edit the recipe, not this file.");
    let _ = writeln!(
        t,
        "# Frame: x east, y north from the start/finish line at National Grid E {:.1}, N {:.1}; z up from the lowest ground around, {:.2} m above Ordnance Datum.",
        b.origin.0, b.origin.1, b.origin.2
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
    let h = &b.heightmap;
    let _ = writeln!(t, "# Measured ground: {} x {} samples, {} m apart, centimetres.", h.cols, h.rows, h.cell);
    let _ = writeln!(t, "[heightmap]");
    let _ = writeln!(t, "file = {height_name:?}");
    let _ = writeln!(t, "origin = [{:.1}, {:.1}]", h.origin.0, h.origin.1);
    let _ = writeln!(t, "cell = {}", h.cell);
    let _ = writeln!(t, "cols = {}", h.cols);
    let _ = writeln!(t, "rows = {}", h.rows);
    let _ = writeln!(t, "scale = {}", build::HEIGHT_SCALE);
    t
}
