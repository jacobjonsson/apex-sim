use crate::{geotiff, grid::Grid, osm, photo, photo_dates, profile, terrain};
use std::io::{BufRead, Write as _};
use std::path::{Path, PathBuf};
use std::time::Duration;

pub const WCS: &str = "https://environment.data.gov.uk/spatialdata/lidar-composite-digital-terrain-model-dtm-1m-2022/wcs";
pub const COVERAGE: &str = "13787b9a-26a4-4775-8523-806d13af58fc__Lidar_Composite_Elevation_DTM_1m";
pub const DSM_WCS: &str = "https://environment.data.gov.uk/spatialdata/lidar-composite-digital-surface-model-first-return-dsm-1m/wcs";
pub const DSM_COVERAGE: &str = "df4e3ec3-315e-48aa-aaaf-b5ae74d7b2bb__Lidar_Composite_Elevation_FZ_DSM_1m";
pub const OVERPASS: &str = "https://overpass-api.de/api/interpreter";
pub const SURVEY_SEARCH: &str = "https://environment.data.gov.uk/backend/catalog/api/tiles/collections/survey/search";
pub const INTENSITY_PRODUCT: &str = "national_lidar_programme_intensity";
const INTENSITY_ESTIMATE: u64 = 45_000_000;
pub const USER_AGENT: &str = "track-import/0.1";
pub const FAR_CAP: u64 = 3;
pub const ATTEMPTS: u32 = 5;
pub const FIRST_WAIT: Duration = Duration::from_secs(10);

#[derive(Debug, Clone)]
pub struct Sources {
    pub bbox: [f64; 4],
    pub terrain: terrain::Source,
    pub dtm_margin: f64,
    pub dtm: PathBuf,
    pub outline: PathBuf,
    pub edges: PathBuf,
    pub dsm: PathBuf,
    pub features: PathBuf,
    pub intensity: Option<PathBuf>,
    pub photo: Option<PathBuf>,
    pub far: Option<FarSources>,
}

#[derive(Debug, Clone)]
pub struct FarSources {
    pub terrain: terrain::Source,
    pub grid: [f64; 4],
    pub cell: f64,
    pub dtm: PathBuf,
    pub dsm: PathBuf,
    pub landuse: PathBuf,
    pub built: PathBuf,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Terrain(Grid),
    Overpass,
    OverpassMaybeEmpty,
    Zip,
    Profiles { grid: Grid, area: [i32; 4] },
    Mosaic { source: terrain::Source, grid: Grid, area: [i32; 4], coverage: &'static str, fill: bool },
    Ranges { grid: Grid, area: [i32; 4] },
    Photo(Grid),
    PhotoTile,
    PhotoDates,
}

#[derive(Debug, Clone)]
pub struct Download {
    pub what: &'static str,
    pub kind: Kind,
    pub path: PathBuf,
    pub url: String,
    pub query: Option<String>,
    pub estimate: u64,
    pub area: String,
    pub cap: Option<u64>,
}

pub fn check_bbox(terrain: terrain::Source, [s, w, n, e]: [f64; 4]) -> Result<(), String> {
    if ![s, w, n, e].iter().all(|v| v.is_finite()) || s >= n || w >= e {
        return Err(format!("bbox must be [south, west, north, east] with south < north and west < east, got {:?}", [s, w, n, e]));
    }
    let ([rs, rw, rn, re], region) = terrain.region();
    if !(rs..=rn).contains(&s) || !(rs..=rn).contains(&n) || !(rw..=re).contains(&w) || !(rw..=re).contains(&e) {
        return Err(format!("bbox {:?} is outside {region}, where the terrain source ({terrain:?}) has data", [s, w, n, e]));
    }
    if (n - s) > 0.2 || (e - w) > 0.3 {
        return Err(format!("bbox {:?} is larger than a circuit needs (> ~20 km)", [s, w, n, e]));
    }
    Ok(())
}

pub fn grid_box(grid: Grid, [s, w, n, e]: [f64; 4], margin: f64) -> [f64; 4] {
    let corners = [(s, w), (s, e), (n, w), (n, e)].map(|(lat, lon)| grid.to_grid(lat, lon));
    let lo = |f: fn(&(f64, f64)) -> f64| corners.iter().map(f).fold(f64::INFINITY, f64::min);
    let hi = |f: fn(&(f64, f64)) -> f64| corners.iter().map(f).fold(f64::NEG_INFINITY, f64::max);
    let down = |v: f64| ((v - margin) / 100.0).floor() * 100.0;
    let up = |v: f64| ((v + margin) / 100.0).ceil() * 100.0;
    [down(lo(|c| c.0)), down(lo(|c| c.1)), up(hi(|c| c.0)), up(hi(|c| c.1))]
}

pub fn dtm_url(g: [f64; 4]) -> String {
    coverage_url(WCS, COVERAGE, g)
}

pub fn dsm_url(g: [f64; 4]) -> String {
    coverage_url(DSM_WCS, DSM_COVERAGE, g)
}

fn coverage_url(wcs: &str, coverage: &str, [e0, n0, e1, n1]: [f64; 4]) -> String {
    format!("{wcs}?service=WCS&version=2.0.1&request=GetCoverage&CoverageId={coverage}&format=image/tiff&subset=E({e0:.0},{e1:.0})&subset=N({n0:.0},{n1:.0})")
}

pub fn far_size(g: [f64; 4], cell: f64) -> (u64, u64) {
    (((g[2] - g[0]) / cell).round() as u64, ((g[3] - g[1]) / cell).round() as u64)
}

pub fn scaled_url(wcs: &str, coverage: &str, g: [f64; 4], cell: f64) -> String {
    let (w, h) = far_size(g, cell);
    format!("{}&SCALESIZE=i({w}),j({h})", coverage_url(wcs, coverage, g))
}

pub fn grid_to_bbox(grid: Grid, [e0, n0, e1, n1]: [f64; 4]) -> [f64; 4] {
    let c = [(e0, n0), (e1, n0), (e0, n1), (e1, n1)].map(|(e, n)| grid.to_wgs84(e, n));
    let lo = |k: fn(&(f64, f64)) -> f64| (c.iter().map(k).fold(f64::INFINITY, f64::min) * 1e4).floor() / 1e4;
    let hi = |k: fn(&(f64, f64)) -> f64| (c.iter().map(k).fold(f64::NEG_INFINITY, f64::max) * 1e4).ceil() / 1e4;
    [lo(|p| p.0), lo(|p| p.1), hi(|p| p.0), hi(|p| p.1)]
}

pub const FAR_NATURAL: &str = "^(wood|water|beach|sand|dune|heath|scrub|grassland|wetland)$";

pub fn landuse_query(bbox: [f64; 4]) -> String {
    let b = overpass_bbox(bbox);
    format!(
        "[out:json][timeout:180];(way[\"landuse\"]{b};relation[\"landuse\"]{b};way[\"natural\"~\"{FAR_NATURAL}\"]{b};relation[\"natural\"~\"{FAR_NATURAL}\"]{b};way[\"barrier\"=\"hedge\"]{b};);out geom;"
    )
}

pub fn built_query(bbox: [f64; 4]) -> String {
    let b = overpass_bbox(bbox);
    format!(
        "[out:json][timeout:180];way[\"building\"]{b};out skel geom qt;way[\"highway\"~\"^(motorway|trunk|primary|secondary)(_link)?$\"]{b};out geom qt;"
    )
}

pub fn far_plan(f: &FarSources) -> Vec<Download> {
    let (w, h) = far_size(f.grid, f.cell);
    let source_grid = f.terrain.grid();
    let bbox = grid_to_bbox(source_grid, f.grid);
    let km2 = area_km2(bbox);
    let [s, we, n, e] = bbox;
    let grid = |what: &str| format!("grid E {:.0}..{:.0}, N {:.0}..{:.0} at {} m ({w} x {h}){what}", f.grid[0], f.grid[2], f.grid[1], f.grid[3], f.cell);
    let Some(dtm) = f.terrain.far_coverage(f.grid, f.cell, false) else {
        return Vec::new();
    };
    let mut plan = if f.terrain.far_surface_only() {
        vec![Download {
            what: dtm.what,
            kind: Kind::Ranges { grid: source_grid, area: f.grid.map(|v| v.round() as i32) },
            path: f.dtm.clone(),
            url: dtm.url,
            query: None,
            estimate: dtm.estimate,
            area: grid(&format!("; the 1024 px blocks that hold it, resampled to {} m", crate::copernicus::CELL)),
            cap: Some(FAR_CAP * dtm.estimate),
        }]
    } else {
        let Some(dsm) = f.terrain.far_coverage(f.grid, f.cell, true) else {
            return Vec::new();
        };
        vec![
            Download {
                what: dtm.what,
                kind: Kind::Terrain(source_grid),
                path: f.dtm.clone(),
                url: dtm.url,
                query: None,
                estimate: dtm.estimate,
                area: grid(""),
                cap: Some(FAR_CAP * dtm.estimate),
            },
            Download {
                what: dsm.what,
                kind: Kind::Terrain(source_grid),
                path: f.dsm.clone(),
                url: dsm.url,
                query: None,
                estimate: dsm.estimate,
                area: grid(", as the far terrain"),
                cap: Some(FAR_CAP * dsm.estimate),
            },
        ]
    };
    let (landuse, built) = f.terrain.far_osm_density();
    let (landuse, built) = ((km2 * landuse) as u64, (km2 * built) as u64);
    plan.extend([
        Download {
            what: "far land use (OSM landuse, natural=wood/water/beach/heath..., barrier=hedge, Overpass JSON)",
            kind: Kind::OverpassMaybeEmpty,
            path: f.landuse.clone(),
            url: OVERPASS.into(),
            query: Some(landuse_query(bbox)),
            estimate: landuse,
            area: format!("lat {s}..{n}, lon {we}..{e} ({km2:.0} km^2)"),
            cap: Some(FAR_CAP * landuse),
        },
        Download {
            what: "far villages and roads (OSM building footprints, motorway..secondary roads, Overpass JSON)",
            kind: Kind::OverpassMaybeEmpty,
            path: f.built.clone(),
            url: OVERPASS.into(),
            query: Some(built_query(bbox)),
            estimate: built,
            area: format!("lat {s}..{n}, lon {we}..{e} ({km2:.0} km^2)"),
            cap: Some(FAR_CAP * built),
        },
    ]);
    plan
}

fn overpass_bbox([s, w, n, e]: [f64; 4]) -> String {
    format!("({s},{w},{n},{e})")
}

pub fn outline_query(bbox: [f64; 4]) -> String {
    format!("[out:json][timeout:60];way[\"highway\"=\"raceway\"]{};out geom;", overpass_bbox(bbox))
}

pub fn edges_query(bbox: [f64; 4]) -> String {
    format!("[out:json][timeout:90];way[\"landuse\"=\"grass\"]{};out geom;", overpass_bbox(bbox))
}

pub fn features_query(bbox: [f64; 4]) -> String {
    let b = overpass_bbox(bbox);
    format!("[out:json][timeout:120];(way[\"barrier\"]{b};way[\"building\"]{b};);out geom;")
}

fn area_km2([s, w, n, e]: [f64; 4]) -> f64 {
    let lat = (0.5 * (s + n)).to_radians();
    (n - s) * 111.2 * (e - w) * 111.2 * lat.cos()
}

pub fn plan(src: &Sources) -> Vec<Download> {
    let grid = src.terrain.grid();
    let g = src.terrain.align(grid_box(grid, src.bbox, src.dtm_margin));
    let (w, h) = (g[2] - g[0], g[3] - g[1]);
    let km2 = area_km2(src.bbox);
    let [s, we, n, e] = src.bbox;
    let ll = format!("lat {s}..{n}, lon {we}..{e} ({km2:.2} km^2)");
    let dtm = src.terrain.dtm(g);
    let mut area = format!("grid E {:.0}..{:.0}, N {:.0}..{:.0} ({:.1} x {:.1} km)", g[0], g[2], g[1], g[3], w / 1000.0, h / 1000.0);
    let tiles = src.terrain.tiles(g).len();
    let kind = if src.terrain.by_profiles() {
        let (cols, rows) = profile::size(g, profile::CELL);
        let n = profile::batches(cols, rows, profile::MAX_SAMPLES).len();
        area += &format!("; {rows} rows of {cols} heights, {} m apart, in {n} requests", profile::CELL);
        Kind::Profiles { grid, area: g.map(|v| v.round() as i32) }
    } else if src.terrain.tiled() {
        area += &format!("; in {tiles} tiles of at most {:.0} km", src.terrain.tile_side() / 1000.0);
        Kind::Mosaic { source: src.terrain, grid, area: g.map(|v| v.round() as i32), coverage: src.terrain.tile_coverage(false), fill: true }
    } else if src.terrain.by_ranges() {
        area += &format!("; resampled to {} m from the 1024 px tiles that hold it", crate::copernicus::CELL);
        Kind::Ranges { grid, area: g.map(|v| v.round() as i32) }
    } else {
        Kind::Terrain(grid)
    };
    let mut p = vec![
        Download { what: dtm.what, kind, path: src.dtm.clone(), url: dtm.url, query: None, estimate: dtm.estimate, area, cap: None },
        Download {
            what: "outline (OSM highway=raceway, Overpass JSON)",
            kind: Kind::Overpass,
            path: src.outline.clone(),
            url: OVERPASS.into(),
            query: Some(outline_query(src.bbox)),
            estimate: ((km2 * 60e3) as u64).max(10_000),
            area: ll.clone(),
            cap: None,
        },
        Download {
            what: "edges (OSM landuse=grass, Overpass JSON)",
            kind: Kind::OverpassMaybeEmpty,
            path: src.edges.clone(),
            url: OVERPASS.into(),
            query: Some(edges_query(src.bbox)),
            estimate: ((km2 * 180e3) as u64).max(20_000),
            area: ll.clone(),
            cap: None,
        },
    ];
    if let Some(dsm) = src.terrain.dsm(g) {
        p.push(Download {
            what: dsm.what,
            kind: if src.terrain.tiled() {
                Kind::Mosaic { source: src.terrain, grid, area: g.map(|v| v.round() as i32), coverage: src.terrain.tile_coverage(true), fill: false }
            } else {
                Kind::Terrain(grid)
            },
            path: src.dsm.clone(),
            url: dsm.url,
            query: None,
            estimate: dsm.estimate,
            area: format!("grid E {:.0}..{:.0}, N {:.0}..{:.0} (as the terrain)", g[0], g[2], g[1], g[3]),
            cap: None,
        });
    }
    if let Some(path) = &src.photo {
        let (g, from) = photo_box(src);
        let svc = photo::Service::of(src.terrain);
        p.push(Download {
            what: svc.what(),
            kind: Kind::Photo(grid),
            path: path.clone(),
            url: svc.url(svc.tiles(g)[0]),
            query: None,
            estimate: svc.estimate(g),
            area: format!(
                "grid E {:.0}..{:.0}, N {:.0}..{:.0} ({from}), {} x {} m at {} m in {} tiles (the first's URL), kept at {} m",
                g[0],
                g[2],
                g[1],
                g[3],
                g[2] - g[0],
                g[3] - g[1],
                svc.fetch_cell(),
                svc.tiles(g).len(),
                photo::CELL
            ),
            cap: None,
        });
        if let (Some(url), Some(dir)) = (photo_dates::url(svc, g), path.parent()) {
            p.push(Download {
                what: "photo dates (IGN BD ORTHO's mosaic graph: the year each shot was flown, WFS GeoJSON)",
                kind: Kind::PhotoDates,
                path: dir.join(photo_dates::FILE),
                url,
                query: None,
                estimate: 30_000_000,
                area: format!("grid E {:.0}..{:.0}, N {:.0}..{:.0} (as the photo)", g[0], g[2], g[1], g[3]),
                cap: None,
            });
        }
    }
    if src.terrain.dsm(g).is_none() {
        return p;
    }
    p.push(Download {
        what: "features (OSM barrier and building ways, Overpass JSON)",
        kind: Kind::OverpassMaybeEmpty,
        path: src.features.clone(),
        url: OVERPASS.into(),
        query: Some(features_query(src.bbox)),
        estimate: ((km2 * 300e3) as u64).max(20_000),
        area: ll,
        cap: None,
    });
    p
}

pub fn survey_aoi([s, w, n, e]: [f64; 4]) -> String {
    format!(r#"{{"type":"Polygon","coordinates":[[[{w},{s}],[{e},{s}],[{e},{n}],[{w},{n}],[{w},{s}]]]}}"#)
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Tile {
    pub id: String,
    pub label: String,
    pub year: String,
    pub uri: String,
}

pub fn intensity_tiles(answer: &str) -> Result<Vec<Tile>, String> {
    let root = serde_json::from_str::<serde_json::Value>(answer).map_err(|e| format!("survey catalogue JSON: {e}"))?;
    let results = root.get("results").and_then(serde_json::Value::as_array).ok_or("survey catalogue: no results list")?;
    let mut tiles: Vec<Tile> = Vec::new();
    for r in results {
        let text = |a: &str, b: &str| r.get(a).and_then(|v| v.get(b)).and_then(serde_json::Value::as_str).map(str::to_string);
        if text("product", "id").as_deref() != Some(INTENSITY_PRODUCT) {
            continue;
        }
        let (Some(id), Some(label), Some(year), Some(uri)) =
            (text("tile", "id"), text("tile", "label"), text("year", "id"), r.get("uri").and_then(serde_json::Value::as_str))
        else {
            return Err("survey catalogue: an intensity result without tile, year or uri".into());
        };
        let tile = Tile { id, label, year, uri: uri.to_string() };
        match tiles.iter_mut().find(|t| t.id == tile.id) {
            Some(t) if t.year < tile.year => *t = tile,
            Some(_) => {}
            None => tiles.push(tile),
        }
    }
    tiles.sort_by(|a, b| a.id.cmp(&b.id));
    Ok(tiles)
}

pub fn intensity_downloads(tiles: &[Tile], dir: &Path) -> Vec<Download> {
    tiles
        .iter()
        .map(|t| Download {
            what: "intensity (EA National LIDAR Programme, 1 m, zip)",
            kind: Kind::Zip,
            path: dir.join(format!("intensity_{}_{}.tif", t.id, t.year)),
            url: t.uri.clone(),
            query: None,
            estimate: INTENSITY_ESTIMATE,
            area: format!("OS tile {} (5 x 5 km), surveyed {}", t.label, t.year),
            cap: None,
        })
        .collect()
}

fn survey_search(bbox: [f64; 4]) -> Result<String, String> {
    let mut answer = String::new();
    with_backoff(
        ATTEMPTS,
        FIRST_WAIT,
        |_| {
            let out = match std::process::Command::new("curl")
                .args(["--silent", "--show-error", "--location", "--connect-timeout", "30", "--max-time", "120", "--user-agent", USER_AGENT])
                .args(["--header", "Content-Type: application/geo+json", "--data", &survey_aoi(bbox), "--write-out", "\n%{http_code}", SURVEY_SEARCH])
                .output()
            {
                Ok(o) => o,
                Err(e) => return Attempt::Fail(format!("could not run curl: {e}")),
            };
            let text = String::from_utf8_lossy(&out.stdout).into_owned();
            let (body, http) = text.rsplit_once('\n').unwrap_or(("", text.as_str()));
            match classify(out.status.code().unwrap_or(-1), http.trim().parse().unwrap_or(0)) {
                Attempt::Ok => {
                    answer = body.to_string();
                    Attempt::Ok
                }
                other => other,
            }
        },
        |wait, why| {
            println!("  survey catalogue: {why}; trying again in {} s", wait.as_secs());
            std::thread::sleep(wait);
        },
    )?;
    Ok(answer)
}

fn unzip_tiff(zip: &Path, to: &Path) -> Result<(), String> {
    let tmp = to.with_extension("unzip");
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).map_err(|e| format!("{}: {e}", tmp.display()))?;
    let result = (|| {
        let out = std::process::Command::new("tar")
            .arg("-xf")
            .arg(zip)
            .arg("-C")
            .arg(&tmp)
            .output()
            .map_err(|e| format!("could not run tar: {e}"))?;
        if !out.status.success() {
            return Err(format!("tar: {}", String::from_utf8_lossy(&out.stderr).trim()));
        }
        let tifs: Vec<PathBuf> = std::fs::read_dir(&tmp)
            .map_err(|e| e.to_string())?
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| p.extension().is_some_and(|x| x.eq_ignore_ascii_case("tif")))
            .collect();
        let [tif] = tifs.as_slice() else { return Err(format!("expected one .tif in the zip, found {}", tifs.len())) };
        let r = geotiff::Raster::read(&std::fs::read(tif).map_err(|e| e.to_string())?)?;
        if r.epsg != Some(27700) {
            return Err(format!("not on the British National Grid (EPSG {:?})", r.epsg));
        }
        std::fs::rename(tif, to).map_err(|e| format!("{}: {e}", to.display()))
    })();
    let _ = std::fs::remove_dir_all(&tmp);
    result
}

pub fn human_size(bytes: u64) -> String {
    match bytes {
        b if b >= 1_000_000 => format!("{:.1} MB", b as f64 / 1e6),
        b => format!("{:.0} KB", (b as f64 / 1e3).max(1.0)),
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Attempt {
    Ok,
    Retry(String),
    Fail(String),
}

pub fn classify(curl_exit: i32, http: u16) -> Attempt {
    match (curl_exit, http) {
        (0, 200..=299) => Attempt::Ok,
        (5..=7 | 28 | 52 | 55 | 56, _) => Attempt::Retry(format!("network error (curl exit {curl_exit})")),
        (_, 429 | 502..=504) => Attempt::Retry(format!("server busy (HTTP {http})")),
        (63, _) => Attempt::Fail("larger than expected, stopped (curl --max-filesize)".into()),
        (0, _) => Attempt::Fail(format!("HTTP {http}")),
        (_, 0) => Attempt::Fail(format!("curl exit {curl_exit}")),
        _ => Attempt::Fail(format!("HTTP {http} (curl exit {curl_exit})")),
    }
}

pub fn check(kind: Kind, bytes: &[u8]) -> Attempt {
    match kind {
        Kind::Terrain(grid) => match geotiff::Raster::read(bytes) {
            Ok(r) if r.epsg.is_some_and(|e| grid.is_epsg(e)) => Attempt::Ok,
            Ok(r) => Attempt::Fail(format!("terrain is not on {} (EPSG {:?})", grid.name(), r.epsg)),
            Err(e) => {
                let head = String::from_utf8_lossy(&bytes[..bytes.len().min(300)]).into_owned();
                Attempt::Fail(format!("not a readable GeoTIFF ({e}); the server said: {head}"))
            }
        },
        Kind::Profiles { .. } | Kind::Mosaic { .. } | Kind::Ranges { .. } | Kind::Photo(_) => Attempt::Ok,
        Kind::PhotoDates => match photo_dates::parse(&String::from_utf8_lossy(bytes)) {
            Ok(_) => Attempt::Ok,
            Err(e) => Attempt::Retry(e),
        },
        Kind::PhotoTile if bytes.starts_with(&[0xFF, 0xD8]) => Attempt::Ok,
        Kind::PhotoTile => {
            let head = String::from_utf8_lossy(&bytes[..bytes.len().min(300)]).into_owned();
            Attempt::Fail(format!("not a JPEG; the server said: {head}"))
        }
        Kind::Zip if bytes.starts_with(b"PK\x03\x04") => Attempt::Ok,
        Kind::Zip => {
            let head = String::from_utf8_lossy(&bytes[..bytes.len().min(300)]).into_owned();
            Attempt::Fail(format!("not a zip file; the server said: {head}"))
        }
        Kind::Overpass | Kind::OverpassMaybeEmpty => {
            let text = String::from_utf8_lossy(bytes);
            if let Ok(root) = serde_json::from_str::<serde_json::Value>(&text)
                && let Some(remark) = root.get("remark").and_then(serde_json::Value::as_str)
                && remark.contains("error")
            {
                return Attempt::Retry(format!("Overpass: {remark}"));
            }
            match osm::parse(&text) {
                Ok(ways) if ways.is_empty() && kind == Kind::Overpass => Attempt::Fail("Overpass found no ways in the bbox".into()),
                Ok(_) => Attempt::Ok,
                Err(e) if text.trim_start().starts_with('<') => Attempt::Retry(format!("Overpass answered with a page, not JSON ({e})")),
                Err(e) => Attempt::Fail(e),
            }
        }
    }
}

pub fn with_backoff(
    attempts: u32,
    first: Duration,
    mut attempt: impl FnMut(u32) -> Attempt,
    mut wait: impl FnMut(Duration, &str),
) -> Result<u32, String> {
    let mut delay = first;
    for k in 1..=attempts {
        match attempt(k) {
            Attempt::Ok => return Ok(k),
            Attempt::Fail(e) => return Err(e),
            Attempt::Retry(e) if k == attempts => return Err(format!("{e}; gave up after {attempts} attempts")),
            Attempt::Retry(e) => {
                wait(delay, &e);
                delay *= 2;
            }
        }
    }
    Err("no attempts".into())
}

pub fn curl_args(d: &Download, out: &Path) -> Vec<String> {
    let mut a: Vec<String> = ["--silent", "--show-error", "--location", "--connect-timeout", "30", "--max-time", "900", "--user-agent", USER_AGENT]
        .map(String::from)
        .into();
    a.extend(["--output".into(), out.display().to_string(), "--write-out".into(), "%{http_code}".into()]);
    if let Some(q) = &d.query {
        a.extend(["--data-urlencode".into(), format!("data={q}")]);
    }
    if let Some(cap) = d.cap {
        a.extend(["--max-filesize".into(), cap.to_string()]);
    }
    a.push(d.url.clone());
    a
}

fn curl_once(d: &Download, part: &Path) -> Attempt {
    curl_run(curl_args(d, part), d.kind, part)
}

fn curl_run(args: Vec<String>, kind: Kind, part: &Path) -> Attempt {
    let out = match std::process::Command::new("curl").args(args).output() {
        Ok(o) => o,
        Err(e) => return Attempt::Fail(format!("could not run curl: {e}")),
    };
    let http = String::from_utf8_lossy(&out.stdout).trim().parse().unwrap_or(0);
    let got = classify(out.status.code().unwrap_or(-1), http);
    if got != Attempt::Ok {
        let err = String::from_utf8_lossy(&out.stderr).trim().to_string();
        return match got {
            Attempt::Retry(e) => Attempt::Retry(format!("{e} {err}").trim().into()),
            Attempt::Fail(e) => Attempt::Fail(format!("{e} {err}").trim().into()),
            Attempt::Ok => unreachable!(),
        };
    }
    match std::fs::read(part) {
        Ok(bytes) => check(kind, &bytes),
        Err(e) => Attempt::Fail(format!("{}: {e}", part.display())),
    }
}

pub fn profile_args(lines: &Path, out: &Path) -> Vec<String> {
    let mut a: Vec<String> = ["--silent", "--show-error", "--connect-timeout", "30", "--max-time", "600", "--user-agent", USER_AGENT].map(String::from).into();
    a.extend(["--output".into(), out.display().to_string(), "--write-out".into(), "%{http_code}".into()]);
    a.extend(["--data-urlencode".into(), format!("InputLineFeatures@{}", lines.display())]);
    for f in profile::form(profile::CELL) {
        a.extend(["--data-urlencode".into(), f]);
    }
    a.push(profile::PROFIL.into());
    a
}

fn fetch_profiles(grid: Grid, g: [f64; 4], part: &Path) -> Result<(), String> {
    let cell = profile::CELL;
    let (cols, rows) = profile::size(g, cell);
    let mut data = vec![profile::NODATA; cols * rows];
    let lines = part.with_extension("lines.json");
    let answer = part.with_extension("answer.json");
    let batches = profile::batches(cols, rows, profile::MAX_SAMPLES);
    let mut result = Ok(());
    for (k, b) in batches.iter().enumerate() {
        if let Err(e) = std::fs::write(&lines, profile::request(grid, g, cell, b.clone())) {
            result = Err(format!("{}: {e}", lines.display()));
            break;
        }
        let attempt = |_| match curl_run(profile_args(&lines, &answer), Kind::Profiles { grid, area: [0; 4] }, &answer) {
            Attempt::Ok => match std::fs::read_to_string(&answer) {
                Ok(text) => profile::place(&text, g, cell, b.clone(), &mut data).map_or_else(|a| a, |_| Attempt::Ok),
                Err(e) => Attempt::Fail(format!("{}: {e}", answer.display())),
            },
            other => other,
        };
        let got = with_backoff(ATTEMPTS, FIRST_WAIT, attempt, |wait, why| {
            println!("  {why}; trying again in {} s", wait.as_secs());
            std::thread::sleep(wait);
        });
        if let Err(e) = got {
            result = Err(format!("rows {}..{}: {e}", b.start, b.end));
            break;
        }
        println!("  rows {}..{} of {rows} ({}/{})", b.start, b.end, k + 1, batches.len());
    }
    let _ = std::fs::remove_file(&lines);
    let _ = std::fs::remove_file(&answer);
    result?;
    let r = profile::raster(grid, g, cell, data)?;
    std::fs::write(part, r.write()).map_err(|e| format!("{}: {e}", part.display()))
}

fn fetch_mosaic(source: terrain::Source, grid: Grid, g: [f64; 4], coverage: &'static str, fill: bool, part: &Path) -> Result<(), String> {
    let cell = source.tile_cell();
    let (cols, rows) = (((g[2] - g[0]) / cell).round() as usize, ((g[3] - g[1]) / cell).round() as usize);
    let mut all = geotiff::Raster::blank(cols, rows, (g[0], g[3]), cell, f32::MAX, Some(grid.epsg()));
    let tiles = source.tiles(g);
    let tile_part = part.with_extension("tile");
    let mut total = 0;
    for (k, t) in tiles.iter().enumerate() {
        let url = if source == terrain::Source::RlpDgm1 {
            crate::rlp::resolve(coverage, t[0], t[1]).map_err(|e| format!("tile E {:.0}, N {:.0}: {e}", t[0], t[1]))?
        } else {
            source.tile_url(coverage, *t)
        };
        let d = Download {
            what: coverage,
            kind: Kind::Terrain(grid),
            path: tile_part.clone(),
            url,
            query: None,
            estimate: 0,
            area: String::new(),
            cap: None,
        };
        let got = with_backoff(
            ATTEMPTS,
            FIRST_WAIT,
            |_| curl_once(&d, &tile_part),
            |wait, why| {
                println!("  {why}; trying again in {} s", wait.as_secs());
                std::thread::sleep(wait);
            },
        );
        let pasted = got.and_then(|_| {
            let bytes = std::fs::read(&tile_part).map_err(|e| format!("{}: {e}", tile_part.display()))?;
            let tile = geotiff::Raster::read(&bytes)?;
            all.paste(&tile)
        });
        let size = std::fs::metadata(&tile_part).map_or(0, |m| m.len());
        total += size;
        let _ = std::fs::remove_file(&tile_part);
        pasted.map_err(|e| format!("tile E {:.0}..{:.0}, N {:.0}..{:.0}: {e}", t[0], t[2], t[1], t[3]))?;
        println!("  tile {}/{}: E {:.0}..{:.0}, N {:.0}..{:.0} ({})", k + 1, tiles.len(), t[0], t[2], t[1], t[3], human_size(size));
    }
    println!("  downloaded {} in {} tiles", human_size(total), tiles.len());
    if fill {
        let filled = all.fill_holes();
        println!("  filled {filled} cells ({:.1} %) without ground data (under buildings, water)", 100.0 * filled as f64 / (cols * rows) as f64);
    }
    std::fs::write(part, all.write()).map_err(|e| format!("{}: {e}", part.display()))
}

pub fn photo_box(src: &Sources) -> ([f64; 4], &'static str) {
    let grid = src.terrain.grid();
    let ways = std::fs::read(&src.outline).ok().and_then(|b| osm::parse(&String::from_utf8_lossy(&b)).ok()).unwrap_or_default();
    let points: Vec<(f64, f64)> = ways.iter().flat_map(|w| w.points.iter().map(|&(lat, lon)| grid.to_grid(lat, lon))).collect();
    match photo::box_around(&points) {
        Some(g) => (g, "round the raceway ways"),
        None => (grid_box(grid, src.bbox, 0.0), "the bbox, until the outline is fetched"),
    }
}

fn fetch_photo(svc: photo::Service, grid: Grid, g: [f64; 4], part: &Path) -> Result<(), String> {
    let mut all = photo::blank(g, grid);
    let tiles = svc.tiles(g);
    let tile_part = part.with_extension("jpg.part");
    let mut total = 0;
    for (k, t) in tiles.iter().enumerate() {

        let d = Download { what: "photo tile", kind: Kind::PhotoTile, path: tile_part.clone(), url: svc.url(*t), query: None, estimate: 0, area: String::new(), cap: None };
        let got = with_backoff(
            ATTEMPTS,
            FIRST_WAIT,
            |_| curl_once(&d, &tile_part),
            |wait, why| {
                println!("  {why}; trying again in {} s", wait.as_secs());
                std::thread::sleep(wait);
            },
        );
        let placed = got.and_then(|_| {
            let bytes = std::fs::read(&tile_part).map_err(|e| format!("{}: {e}", tile_part.display()))?;
            svc.place(&mut all, *t, &bytes)
        });
        let size = std::fs::metadata(&tile_part).map_or(0, |m| m.len());
        total += size;
        let _ = std::fs::remove_file(&tile_part);
        placed.map_err(|e| format!("tile E {:.0}..{:.0}, N {:.0}..{:.0}: {e}", t[0], t[2], t[1], t[3]))?;
        println!("  tile {}/{}: E {:.0}..{:.0}, N {:.0}..{:.0} ({})", k + 1, tiles.len(), t[0], t[2], t[1], t[3], human_size(size));
    }
    println!("  downloaded {} in {} tiles", human_size(total), tiles.len());
    std::fs::write(part, all.write()).map_err(|e| format!("{}: {e}", part.display()))
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Options {
    pub dry_run: bool,
    pub force: bool,
    pub far_only: bool,
    pub yes: bool,
}

pub fn run(src: &Sources, data: &Path, opts: Options) -> Result<(), Box<dyn std::error::Error>> {
    check_bbox(src.terrain, src.bbox)?;
    if !src.terrain.has_intensity() && src.intensity.is_some() {
        return Err(format!("the terrain source {:?} has no LiDAR intensity tiles yet: drop `intensity` from the recipe", src.terrain).into());
    }
    let mut all = if opts.far_only { Vec::new() } else { plan(src) };
    match &src.far {
        Some(f) => {
            check_bbox(src.terrain.far_source(), grid_to_bbox(src.terrain.grid(), f.grid))?;
            all.extend(far_plan(f));
        }
        None if opts.far_only => return Err("--far: the recipe has no [far] table".into()),
        None => {}
    }
    if let Some(dir) = src.intensity.as_ref().filter(|_| !opts.far_only) {
        let tiles = intensity_tiles(&survey_search(src.bbox)?)?;
        if tiles.is_empty() {
            return Err("the survey catalogue has no National LIDAR Programme intensity tiles here; drop `intensity` from the recipe".into());
        }
        all.extend(intensity_downloads(&tiles, dir));
    }
    let todo: Vec<&Download> = all.iter().filter(|d| opts.force || !d.path.exists()).collect();
    for d in &all {
        let state = if todo.iter().any(|t| t.path == d.path) {
            if d.path.exists() { "replace" } else { "download" }
        } else {
            "keep (already on disk; --force to fetch again)"
        };
        println!("{}: {}", d.what, crate::slashed(d.path.strip_prefix(data).unwrap_or(&d.path)));
        println!("  area:   {}", d.area);
        println!("  url:    {}", d.url);
        if let Some(q) = &d.query {
            println!("  query:  {q}");
        }
        println!("  size:   ~{} (estimate){}", human_size(d.estimate), d.cap.map_or(String::new(), |c| format!("; stops past {}", human_size(c))));
        println!("  action: {state}");
    }
    let far_grids = src.far.as_ref().map(|_| src.terrain.far_source()).filter(|&f| f != src.terrain);
    let mut licences = Vec::new();
    if !(opts.far_only && far_grids.is_some()) {
        licences.push(src.terrain.licence_line().to_string());
    }
    if let Some(f) = far_grids {
        licences.push(format!("the far land's grids: {}", f.licence_line()));
    }
    licences.push("OpenStreetMap data (c) OpenStreetMap contributors, ODbL 1.0".into());
    if src.photo.is_some() && !opts.far_only {
        licences.push(photo::Service::of(src.terrain).licence_line().to_string());
    }
    println!("Licences: {}.", licences.join("; "));
    if todo.is_empty() {
        println!("Nothing to download.");
        return Ok(());
    }
    let total: u64 = todo.iter().map(|d| d.estimate).sum();
    if opts.dry_run {
        println!("Dry run: would download {} file(s), ~{} in all. Nothing downloaded.", todo.len(), human_size(total));
        return Ok(());
    }
    if opts.yes {
        println!("Downloading {} file(s), ~{} in all (--yes: OKed already).", todo.len(), human_size(total));
    } else {
        print!("Download {} file(s), ~{} in all? [y/N] ", todo.len(), human_size(total));
        std::io::stdout().flush()?;
        let mut answer = String::new();
        std::io::stdin().lock().read_line(&mut answer)?;
        if !matches!(answer.trim().to_ascii_lowercase().as_str(), "y" | "yes") {
            println!("Not downloading.");
            return Ok(());
        }
    }
    for d in todo {
        if let Some(dir) = d.path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        let part = d.path.with_extension("part");
        println!("fetching {} ...", crate::slashed(&d.path));
        let result = match d.kind {
            Kind::Profiles { grid, area } => fetch_profiles(grid, area.map(f64::from), &part).map(|()| 1),
            Kind::Mosaic { source, grid, area, coverage, fill } => fetch_mosaic(source, grid, area.map(f64::from), coverage, fill, &part).map(|()| 1),
            Kind::Ranges { grid, area } => crate::copernicus::fetch(grid, area.map(f64::from), &part).map(|()| 1),

            Kind::Photo(grid) => fetch_photo(photo::Service::of(src.terrain), grid, photo_box(src).0, &part).map(|()| 1),
            _ => with_backoff(
                ATTEMPTS,
                FIRST_WAIT,
                |_| curl_once(d, &part),
                |wait, why| {
                    println!("  {why}; trying again in {} s", wait.as_secs());
                    std::thread::sleep(wait);
                },
            ),
        };
        match result {
            Ok(_) if d.kind == Kind::Zip => {
                let unzipped = unzip_tiff(&part, &d.path);
                let _ = std::fs::remove_file(&part);
                unzipped.map_err(|e| format!("{}: {e}", d.path.display()))?;
                println!("  {} ({})", crate::slashed(&d.path), human_size(std::fs::metadata(&d.path)?.len()));
            }
            Ok(_) => {
                std::fs::rename(&part, &d.path)?;
                println!("  {} ({})", crate::slashed(&d.path), human_size(std::fs::metadata(&d.path)?.len()));
            }
            Err(e) => {
                let _ = std::fs::remove_file(&part);
                return Err(format!("{}: {e}", d.path.display()).into());
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const BRANDS: [f64; 4] = [51.3560, 0.2550, 51.3615, 0.2660];

    fn sources() -> Sources {
        Sources { bbox: BRANDS, terrain: terrain::Source::EnvironmentAgency, dtm_margin: 600.0, dtm: "d/t.tif".into(), outline: "d/o.json".into(), edges: "d/e.json".into(), dsm: "d/s.tif".into(), features: "d/f.json".into(), intensity: None, photo: None, far: None }
    }

    #[test]
    fn grid_box_holds_the_bbox_and_margin() {
        let g = grid_box(Grid::Osgb, BRANDS, 600.0);
        assert!(g.iter().all(|v| v % 100.0 == 0.0), "{g:?}");
        for (lat, lon) in [(51.3560, 0.2550), (51.3615, 0.2660), (51.3560, 0.2660), (51.3615, 0.2550)] {
            let (e, n) = Grid::Osgb.to_grid(lat, lon);
            assert!(e - g[0] >= 600.0 && g[2] - e >= 600.0 && n - g[1] >= 600.0 && g[3] - n >= 600.0, "{g:?} {e} {n}");
        }
        let hand = [556_400.0, 163_600.0, 558_500.0, 165_600.0];
        assert!(g.iter().zip(hand).all(|(a, b)| (a - b).abs() <= 200.0), "{g:?}");
    }

    #[test]
    fn urls_and_queries() {
        let url = dtm_url([556_400.0, 163_600.0, 558_500.0, 165_600.0]);
        assert_eq!(
            url,
            "https://environment.data.gov.uk/spatialdata/lidar-composite-digital-terrain-model-dtm-1m-2022/wcs?service=WCS&version=2.0.1&request=GetCoverage&CoverageId=13787b9a-26a4-4775-8523-806d13af58fc__Lidar_Composite_Elevation_DTM_1m&format=image/tiff&subset=E(556400,558500)&subset=N(163600,165600)"
        );
        assert_eq!(outline_query(BRANDS), "[out:json][timeout:60];way[\"highway\"=\"raceway\"](51.356,0.255,51.3615,0.266);out geom;");
        assert!(edges_query(BRANDS).contains("way[\"landuse\"=\"grass\"](51.356,0.255,51.3615,0.266)"));
    }

    #[test]
    fn plan_names_five_files_with_sizes() {
        let p = plan(&sources());
        assert_eq!(p.len(), 5);
        assert_eq!(p[0].kind, Kind::Terrain(Grid::Osgb));
        assert!(p[0].query.is_none() && p[0].url.starts_with(WCS));
        assert!((15_000_000..30_000_000).contains(&p[0].estimate), "{}", p[0].estimate);
        assert!(p[1].query.as_deref().unwrap().contains("raceway") && p[2].query.as_deref().unwrap().contains("grass"));
        assert!(p[1..3].iter().chain(&p[4..]).all(|d| d.url == OVERPASS && d.estimate < 2_000_000));
        assert_eq!(p[3].kind, Kind::Terrain(Grid::Osgb));
        assert_eq!(p[3].url, p[0].url.replace(WCS, DSM_WCS).replace(COVERAGE, DSM_COVERAGE));
        assert!(p[4].query.as_deref().unwrap().contains("barrier") && p[4].query.as_deref().unwrap().contains("building"));
        assert_eq!(human_size(20_972_099), "21.0 MB");
        assert_eq!(human_size(26_074), "26 KB");
    }

    #[test]
    fn bbox_checks() {
        let ea = terrain::Source::EnvironmentAgency;
        assert!(check_bbox(ea, BRANDS).is_ok());
        assert!(check_bbox(ea, [51.36, 0.26, 51.35, 0.27]).is_err());
        assert!(check_bbox(ea, [48.0, 2.0, 48.1, 2.1]).is_err());
        assert!(check_bbox(ea, [51.0, 0.0, 52.0, 1.0]).is_err());
    }

    #[test]
    fn curl_gets_a_generic_agent_and_posts_the_query() {
        let p = plan(&sources());
        let a = curl_args(&p[1], Path::new("o.part"));
        let i = a.iter().position(|s| s == "--user-agent").unwrap();
        assert_eq!(a[i + 1], USER_AGENT);
        assert!(a.contains(&format!("data={}", outline_query(BRANDS))));
        assert_eq!(a.last().unwrap(), OVERPASS);
        let t = curl_args(&p[0], Path::new("t.part"));
        assert!(!t.iter().any(|s| s == "--data-urlencode"));
    }

    #[test]
    fn classifies_busy_and_broken_answers() {
        assert_eq!(classify(0, 200), Attempt::Ok);
        assert!(matches!(classify(0, 429), Attempt::Retry(_)));
        assert!(matches!(classify(22, 504), Attempt::Retry(_)));
        assert!(matches!(classify(28, 0), Attempt::Retry(_)));
        assert!(matches!(classify(0, 404), Attempt::Fail(_)));
        assert!(matches!(classify(22, 400), Attempt::Fail(_)));
        assert!(matches!(classify(3, 0), Attempt::Fail(_)));
    }

    #[test]
    fn checks_answers() {
        let busy = br#"{"elements": [], "remark": "runtime error: Query timed out in \"query\" at line 1 after 61 seconds."}"#;
        assert!(matches!(check(Kind::Overpass, busy), Attempt::Retry(_)));
        assert!(matches!(check(Kind::Overpass, b"<html>Too Many Requests</html>"), Attempt::Retry(_)));
        assert!(matches!(check(Kind::Overpass, br#"{"elements": []}"#), Attempt::Fail(_)));
        assert_eq!(check(Kind::OverpassMaybeEmpty, br#"{"elements": []}"#), Attempt::Ok);
        assert!(matches!(check(Kind::OverpassMaybeEmpty, busy), Attempt::Retry(_)));
        let way = br#"{"elements": [{"type": "way", "id": 1, "nodes": [1, 2], "geometry": [{"lat": 51.0, "lon": 0.1}, {"lat": 51.1, "lon": 0.1}]}]}"#;
        assert_eq!(check(Kind::Overpass, way), Attempt::Ok);
        assert!(matches!(check(Kind::Terrain(Grid::Osgb), b"<ows:ExceptionReport/>"), Attempt::Fail(_)));
    }

    #[test]
    fn backs_off_exponentially_then_gives_up() {
        let mut waits = Vec::new();
        let r = with_backoff(5, Duration::from_secs(10), |k| if k < 3 { Attempt::Retry("busy".into()) } else { Attempt::Ok }, |d, _| waits.push(d.as_secs()));
        assert_eq!(r, Ok(3));
        assert_eq!(waits, [10, 20]);

        waits.clear();
        let r = with_backoff(4, Duration::from_secs(10), |_| Attempt::Retry("busy".into()), |d, _| waits.push(d.as_secs()));
        assert!(r.unwrap_err().contains("gave up after 4"));
        assert_eq!(waits, [10, 20, 40]);

        let mut calls = 0;
        let r = with_backoff(
            5,
            Duration::from_secs(10),
            |_| {
                calls += 1;
                Attempt::Fail("404".into())
            },
            |_, _| panic!("no wait after a hard failure"),
        );
        assert_eq!((r, calls), (Err("404".into()), 1));
    }

    #[test]
    fn far_plan_scales_down_and_caps() {
        let f = FarSources {
            terrain: terrain::Source::EnvironmentAgency,
            grid: [551_400.0, 158_600.0, 563_500.0, 170_600.0],
            cell: 10.0,
            dtm: "d/a.tif".into(),
            dsm: "d/b.tif".into(),
            landuse: "d/c.json".into(),
            built: "d/e.json".into(),
        };
        let p = far_plan(&f);
        assert_eq!(p.len(), 4);
        assert_eq!(
            p[0].url,
            format!("{WCS}?service=WCS&version=2.0.1&request=GetCoverage&CoverageId={COVERAGE}&format=image/tiff&subset=E(551400,563500)&subset=N(158600,170600)&SCALESIZE=i(1210),j(1200)")
        );
        assert!(p[1].url.starts_with(DSM_WCS) && p[1].url.contains(DSM_COVERAGE) && p[1].url.ends_with("&SCALESIZE=i(1210),j(1200)"));
        assert_eq!(p[0].estimate, 1210 * 1200 * 13 / 2);
        let total: u64 = p[..3].iter().map(|d| d.estimate).sum();
        assert!(total < 25_000_000, "{total}");
        assert!((5_000_000..20_000_000).contains(&p[3].estimate), "{}", p[3].estimate);
        assert_eq!((p[3].url.as_str(), p[3].kind, p[3].area.as_str()), (OVERPASS, Kind::OverpassMaybeEmpty, p[2].area.as_str()));
        let q = p[3].query.as_deref().unwrap();
        for part in ["way[\"building\"](", "out skel geom qt;", "way[\"highway\"~\"^(motorway|trunk|primary|secondary)(_link)?$\"](", "out geom qt;"] {
            assert!(q.contains(part), "{part}: {q}");
        }
        assert!(p.iter().all(|d| d.cap.is_some_and(|c| c == FAR_CAP * d.estimate)));
        let a = curl_args(&p[0], Path::new("x.part"));
        assert!(a.windows(2).any(|w| w[0] == "--max-filesize" && w[1] == (FAR_CAP * p[0].estimate).to_string()));
        assert!(!curl_args(&plan(&sources())[0], Path::new("x.part")).iter().any(|s| s == "--max-filesize"));
        let b = grid_to_bbox(Grid::Osgb, f.grid);
        for (e, n) in [(551_400.0, 158_600.0), (563_500.0, 158_600.0), (551_400.0, 170_600.0), (563_500.0, 170_600.0)] {
            let (lat, lon) = Grid::Osgb.to_wgs84(e, n);
            assert!(lat >= b[0] && lat <= b[2] && lon >= b[1] && lon <= b[3], "{b:?} {lat} {lon}");
        }
        assert!(check_bbox(terrain::Source::EnvironmentAgency, b).is_ok());
        let q = p[2].query.as_deref().unwrap();
        for part in ["way[\"landuse\"]", "relation[\"landuse\"]", "way[\"natural\"~\"^(wood|water|beach|", "relation[\"natural\"~\"^(wood|", "way[\"barrier\"=\"hedge\"]", "out geom;"] {
            assert!(q.contains(part), "{part}: {q}");
        }
        assert!(matches!(classify(63, 200), Attempt::Fail(_)));
    }

    #[test]
    fn far_plan_from_ahn4() {
        let f = FarSources {
            terrain: terrain::Source::Ahn4,
            grid: [93_600.0, 483_400.0, 105_600.0, 495_400.0],
            cell: 10.0,
            dtm: "d/a.tif".into(),
            dsm: "d/b.tif".into(),
            landuse: "d/c.json".into(),
            built: "d/e.json".into(),
        };
        let p = far_plan(&f);
        assert_eq!(p.len(), 4);
        assert_eq!(
            p[0].url,
            format!("{}?service=WCS&request=GetCoverage&version=2.0.1&coverageId=dtm_05m&format=image/tiff&subset=x(93600,105600)&subset=y(483400,495400)&SCALESIZE=x(1200),y(1200)", terrain::AHN_WCS)
        );
        assert_eq!(p[1].url, p[0].url.replace("dtm_05m", "dsm_05m"));
        assert!(p[..2].iter().all(|d| d.kind == Kind::Terrain(Grid::Rd) && d.cap == Some(FAR_CAP * d.estimate)));
        assert!((3_500_000..6_000_000).contains(&p[0].estimate), "{}", p[0].estimate);
        let b = grid_to_bbox(Grid::Rd, f.grid);
        assert!(check_bbox(terrain::Source::Ahn4, b).is_ok(), "{b:?}");
        assert!(p[2].area.contains(&format!("lat {}..{}", b[0], b[2])), "{}", p[2].area);
    }

    #[test]
    fn far_plan_from_copernicus() {
        let f = FarSources {
            terrain: terrain::Source::IgnLidarHd,
            grid: [506_600.0, 5_184_000.0, 518_600.0, 5_196_000.0],
            cell: 10.0,
            dtm: "d/a.tif".into(),
            dsm: "d/b.tif".into(),
            landuse: "d/c.json".into(),
            built: "d/e.json".into(),
        };
        let p = far_plan(&f);
        assert_eq!(p.len(), 3);
        assert_eq!((p[0].kind, p[0].path.as_path()), (Kind::Ranges { grid: Grid::Utm(31), area: [506_600, 5_184_000, 518_600, 5_196_000] }, Path::new("d/a.tif")));
        assert_eq!(p[0].url, crate::copernicus::tile_url(46, 3));
        assert_eq!(p[0].estimate, crate::copernicus::HEADER_BYTES + 2_700_000);
        assert!(p[1].query.as_deref().is_some_and(|q| q.contains("way[\"landuse\"]")) && p[2].query.as_deref().is_some_and(|q| q.contains("way[\"building\"]")));
        assert!(check_bbox(f.terrain.far_source(), grid_to_bbox(Grid::Utm(31), f.grid)).is_ok());
    }

    #[test]
    fn plans_the_photo_round_the_raceway() {
        let dir = std::env::temp_dir().join(format!("track-import-photo-plan-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let src = Sources {
            bbox: [52.3820, 4.5340, 52.3960, 4.5570],
            terrain: terrain::Source::Ahn4,
            outline: dir.join("osm_raceway.json"),
            photo: Some(dir.join("photo.tif")),
            ..sources()
        };
        let before = plan(&src);
        let p = before.iter().find(|d| matches!(d.kind, Kind::Photo(Grid::Rd))).unwrap();
        assert!(p.area.contains("the bbox, until the outline is fetched"), "{}", p.area);
        let raceway = br#"{"elements": [{"type": "way", "id": 1, "nodes": [1, 2], "geometry": [{"lat": 52.385, "lon": 4.540}, {"lat": 52.392, "lon": 4.552}]}]}"#;
        std::fs::write(&src.outline, raceway).unwrap();
        let (g, from) = photo_box(&src);
        assert_eq!(from, "round the raceway ways");
        let (a, b) = (Grid::Rd.to_grid(52.385, 4.540), Grid::Rd.to_grid(52.392, 4.552));
        assert!(g[0] <= a.0 - photo::MARGIN && g[2] >= b.0 + photo::MARGIN && g[1] <= a.1 - photo::MARGIN && g[3] >= b.1 + photo::MARGIN, "{g:?}");
        assert!(g[0] > a.0 - photo::MARGIN - 10.0 && g[3] < b.1 + photo::MARGIN + 10.0, "{g:?}");
        let after = plan(&src);
        let p = after.iter().find(|d| matches!(d.kind, Kind::Photo(_))).unwrap();
        assert_eq!(p.url, photo::Service::Pdok.url(photo::Service::Pdok.tiles(g)[0]));
        assert!(plan(&Sources { photo: None, ..src.clone() }).iter().all(|d| !matches!(d.kind, Kind::Photo(_))));
        assert_eq!(check(Kind::PhotoTile, &[0xFF, 0xD8, 0xFF, 0xE0]), Attempt::Ok);
        assert!(matches!(check(Kind::PhotoTile, b"<?xml version=\"1.0\"?><ServiceExceptionReport>"), Attempt::Fail(_)));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn picks_the_latest_intensity_tile_per_square() {
        let answer = r#"{"count":4,"results":[
            {"product":{"id":"lidar_composite_dtm"},"year":{"id":"2022"},"tile":{"id":"TM0080","label":"TM08nw"},"uri":"https://x/dtm"},
            {"product":{"id":"national_lidar_programme_intensity"},"year":{"id":"2017"},"tile":{"id":"TM0080","label":"TM08nw"},"uri":"https://x/i2017"},
            {"product":{"id":"national_lidar_programme_intensity"},"year":{"id":"2021"},"tile":{"id":"TM0080","label":"TM08nw"},"uri":"https://x/i2021"},
            {"product":{"id":"national_lidar_programme_intensity"},"year":{"id":"2018"},"tile":{"id":"TL9585","label":"TL98ne"},"uri":"https://x/tl"}]}"#;
        let tiles = intensity_tiles(answer).unwrap();
        assert_eq!(tiles.iter().map(|t| (t.id.as_str(), t.year.as_str())).collect::<Vec<_>>(), [("TL9585", "2018"), ("TM0080", "2021")]);
        let d = intensity_downloads(&tiles, Path::new("raw/an_ea_track"));
        assert_eq!(d[1].path, Path::new("raw/an_ea_track").join("intensity_TM0080_2021.tif"));
        assert_eq!((d[1].url.as_str(), d[1].kind), ("https://x/i2021", Kind::Zip));
        assert_eq!(check(Kind::Zip, b"PK\x03\x04rest"), Attempt::Ok);
        assert!(matches!(check(Kind::Zip, b"<html>"), Attempt::Fail(_)));
        assert!(survey_aoi(BRANDS).starts_with(r#"{"type":"Polygon","coordinates":[[[0.255,51.356],"#));
    }

}
