//! Copernicus DEM GLO-30 (APE-416): the worldwide fallback terrain, from
//! the AWS open-data bucket's cloud-optimised GeoTIFFs.
//!
//! One file a 1 x 1 degree cell, named by its south-west corner
//! (`Copernicus_DSM_COG_10_N46_00_E003_00_DEM`; S and W south and west of
//! zero), 30-45 MB: 32-bit floats on WGS84 latitude and longitude, deflate
//! with the floating-point predictor, in 1024 px tiles, PixelIsPoint
//! (the tie point is pixel (0, 0)'s centre, on the cell's north-west
//! corner), heights above the EGM2008 geoid. 3600 rows of 1 arc-second;
//! the columns are 1 arc-second up to 50 degrees, 1.5 to 60, 2 to 70, 3
//! to 80 and wider nearer the poles. Open sea has no file.
//!
//! It is a surface model from radar (TanDEM-X, 2011-2015): woods and
//! buildings stand in it, and its ~30 m posts smooth a circuit's cuttings
//! and banks away. The build treats it as coarse terrain (`build`,
//! APE-174): heights smoothed along the lap, no bank measured.
//!
//! `fetch` reads each file's first 64 KB (the header: the tiles' offsets
//! and lengths), then only the 1024 px tiles that hold the box, each by an
//! HTTP Range request (about 1.5-2.7 MB a tile; a circuit usually needs
//! one or two), decodes them (`geotiff::Blocks`) and samples them
//! bilinearly onto a [`CELL`] grid on the recipe's UTM zone, written as
//! the DTM GeoTIFF the build reads. Within a pixel of a whole degree the
//! bilinear weights stop at the file's last post (no posts are read
//! across files).

use crate::fetch;
use crate::geotiff::{Header, Raster};
use crate::grid::Grid;
use std::path::Path;
use std::process::Command;

/// The bucket.
pub const BUCKET: &str = "https://copernicus-dem-30m.s3.amazonaws.com";
/// The cell it is resampled to [m]: finer than its posts, so the
/// bilinear surface between them is kept.
pub const CELL: f64 = 10.0;
/// The header read from each file: the IFDs and the tile lists (the first
/// IFD and its 16 offsets are in the first 600 bytes).
pub const HEADER_BYTES: u64 = 65_536;
/// A 1024 px tile's size, roughly (1.4-2.7 MB over land).
const TILE_BYTES: u64 = 2_700_000;
/// Rows a degree.
const ROWS: f64 = 3600.0;
/// Pixels a tile side.
const TILE_PX: f64 = 1024.0;

/// The attribution its licence asks for, exactly.
pub const ATTRIBUTION: &str = "© DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved";
pub const CREDITS: &str = "Terrain: Copernicus DEM GLO-30, 1 arc-second (a surface model: woods and buildings are in it), resampled to 10 m, © DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved.";
pub const LICENCE: &str = "Copernicus DEM GLO-30 licence (free use worldwide, with the attribution in the credits)";
pub const LICENCE_LINE: &str = "Copernicus DEM GLO-30 from the AWS open-data bucket, free use with the attribution: © DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved";

/// The file of the degree cell whose south-west corner is (lat, lon).
pub fn tile_name(lat: i32, lon: i32) -> String {
    let ns = if lat < 0 { 'S' } else { 'N' };
    let ew = if lon < 0 { 'W' } else { 'E' };
    format!("Copernicus_DSM_COG_10_{ns}{:02}_00_{ew}{:03}_00_DEM", lat.unsigned_abs(), lon.unsigned_abs())
}

pub fn tile_url(lat: i32, lon: i32) -> String {
    let name = tile_name(lat, lon);
    format!("{BUCKET}/{name}/{name}.tif")
}

/// Arc-seconds between columns in the degree cell whose south-west
/// corner is at `lat`.
pub fn lon_step(lat: i32) -> f64 {
    let a = lat.unsigned_abs().min((lat + 1).unsigned_abs());
    match a {
        0..50 => 1.0,
        50..60 => 1.5,
        60..70 => 2.0,
        70..80 => 3.0,
        80..85 => 5.0,
        _ => 10.0,
    }
}

/// The latitude/longitude box [south, west, north, east] round grid box
/// `g`, padded by two posts.
fn bbox_of(grid: Grid, g: [f64; 4]) -> [f64; 4] {
    let [s, w, n, e] = fetch::grid_to_bbox(grid, g);
    let pad = 2.0 * 10.0 / ROWS;
    [s - pad, w - pad, n + pad, e + pad]
}

/// The degree cells a box touches, (lat, lon) of each south-west corner,
/// from the north-west.
pub fn cells([s, w, n, e]: [f64; 4]) -> Vec<(i32, i32)> {
    let mut out = Vec::new();
    for lat in (s.floor() as i32..=n.floor() as i32).rev() {
        for lon in w.floor() as i32..=e.floor() as i32 {
            out.push((lat, lon));
        }
    }
    out
}

/// The 1024 px tiles of a cell's file a box needs: [first, last] tile row
/// and column, from the cell's nominal layout (rows from its north edge;
/// one more post round the box for the bilinear weights).
fn tile_span((lat, lon): (i32, i32), [s, w, n, e]: [f64; 4]) -> ([usize; 2], [usize; 2]) {
    let step = lon_step(lat) / 3600.0;
    let (cols, rows) = ((1.0 / step).round(), ROWS);
    let row = |la: f64| ((f64::from(lat) + 1.0 - la) * ROWS).clamp(0.0, rows - 1.0);
    let col = |lo: f64| ((lo - f64::from(lon)) / step).clamp(0.0, cols - 1.0);
    let t = |v: f64| (v / TILE_PX).floor() as usize;
    ([t((row(n) - 1.0).max(0.0)), t((row(s) + 1.0).min(rows - 1.0))], [t((col(w) - 1.0).max(0.0)), t((col(e) + 1.0).min(cols - 1.0))])
}

/// The first file's URL, for `fetch --dry-run`.
pub fn first_url(grid: Grid, g: [f64; 4]) -> String {
    let (lat, lon) = cells(bbox_of(grid, g))[0];
    tile_url(lat, lon)
}

/// Rough download size: each file's header and the tiles the box needs.
pub fn estimate(grid: Grid, g: [f64; 4]) -> u64 {
    let b = bbox_of(grid, g);
    cells(b)
        .iter()
        .map(|&c| {
            let ([r0, r1], [c0, c1]) = tile_span(c, b);
            HEADER_BYTES + ((r1 - r0 + 1) * (c1 - c0 + 1)) as u64 * TILE_BYTES
        })
        .sum()
}

/// Bytes `first..=last` of `url` into `part`: Ok(None) where there is no
/// file (open sea), else the bytes. Retried like a download.
fn range(url: &str, first: u64, last: u64, part: &Path) -> Result<Option<Vec<u8>>, String> {
    let mut missing = false;
    fetch::with_backoff(
        fetch::ATTEMPTS,
        fetch::FIRST_WAIT,
        |_| {
            let out = match Command::new("curl")
                .args(["--silent", "--show-error", "--location", "--connect-timeout", "30", "--max-time", "300", "--user-agent", fetch::USER_AGENT])
                .args(["--range", &format!("{first}-{last}"), "--max-filesize", &(last - first + 1 + 4096).to_string()])
                .arg("--output")
                .arg(part)
                .args(["--write-out", "%{http_code}", url])
                .output()
            {
                Ok(o) => o,
                Err(e) => return fetch::Attempt::Fail(format!("could not run curl: {e}")),
            };
            let http: u16 = String::from_utf8_lossy(&out.stdout).trim().parse().unwrap_or(0);
            // S3 answers 403 for a key that is not there (no listing rights).
            if http == 404 || http == 403 {
                missing = true;
                return fetch::Attempt::Ok;
            }
            match fetch::classify(out.status.code().unwrap_or(-1), http) {
                fetch::Attempt::Ok if http != 206 => fetch::Attempt::Fail(format!("HTTP {http}: the server did not answer the range")),
                other => other,
            }
        },
        |wait, why| {
            println!("  {why}; trying again in {} s", wait.as_secs());
            std::thread::sleep(wait);
        },
    )?;
    if missing {
        let _ = std::fs::remove_file(part);
        return Ok(None);
    }
    let bytes = std::fs::read(part).map_err(|e| format!("{}: {e}", part.display()))?;
    let _ = std::fs::remove_file(part);
    if bytes.len() as u64 != last - first + 1 && last - first + 1 != HEADER_BYTES {
        return Err(format!("{url}: asked for {} bytes, got {}", last - first + 1, bytes.len()));
    }
    Ok(Some(bytes))
}

/// One degree cell's posts, those read (NaN elsewhere); None: open sea.
struct Cell {
    lat: i32,
    lon: i32,
    posts: Option<(Header, Vec<f32>)>,
}

impl Cell {
    /// Bilinear height at (lat, lon) inside the cell; None where a post
    /// it needs was not read.
    fn height(&self, lat: f64, lon: f64) -> Option<f64> {
        let Some((h, data)) = &self.posts else { return Some(0.0) };
        let (cols, rows) = (h.blocks.cols, h.blocks.rows);
        let fx = ((lon - h.origin.0) / h.pixel.0).clamp(0.0, (cols - 1) as f64);
        let fy = ((h.origin.1 - lat) / h.pixel.1).clamp(0.0, (rows - 1) as f64);
        let (c, r) = (fx.floor() as usize, fy.floor() as usize);
        let (c1, r1) = ((c + 1).min(cols - 1), (r + 1).min(rows - 1));
        let (u, v) = (fx - c as f64, fy - r as f64);
        let at = |c: usize, r: usize| Some(f64::from(data[r * cols + c])).filter(|x| x.is_finite());
        Some((at(c, r)? * (1.0 - u) + at(c1, r)? * u) * (1.0 - v) + (at(c, r1)? * (1.0 - u) + at(c1, r1)? * u) * v)
    }
}

/// Reads the tiles over grid box `g` and writes the heights, resampled to
/// [`CELL`] on `grid`, to `part` as a GeoTIFF. Prints what it reads.
pub fn fetch(grid: Grid, g: [f64; 4], part: &Path) -> Result<(), String> {
    let b = bbox_of(grid, g);
    let tmp = part.with_extension("range");
    let mut total = 0u64;
    let mut read: Vec<Cell> = Vec::new();
    for (lat, lon) in cells(b) {
        let url = tile_url(lat, lon);
        let Some(head) = range(&url, 0, HEADER_BYTES - 1, &tmp)? else {
            println!("  {}: no file (open sea): height 0", tile_name(lat, lon));
            read.push(Cell { lat, lon, posts: None });
            continue;
        };
        total += head.len() as u64;
        let h = Header::read(&head).map_err(|e| format!("{url}: {e}"))?;
        if !h.point || h.epsg != Some(4326) {
            return Err(format!("{url}: expected PixelIsPoint on WGS84 (EPSG:4326), got point {} EPSG {:?}", h.point, h.epsg));
        }
        // The posts the box needs, and one more round it.
        let (cols, rows) = (h.blocks.cols, h.blocks.rows);
        let col = |lo: f64| (lo - h.origin.0) / h.pixel.0;
        let row = |la: f64| (h.origin.1 - la) / h.pixel.1;
        let span = |a: f64, b: f64, n: usize| ((a.floor() - 1.0).clamp(0.0, (n - 1) as f64) as usize, (b.ceil() + 1.0).clamp(0.0, (n - 1) as f64) as usize);
        let (c0, c1) = span(col(b[1]), col(b[3]), cols);
        let (r0, r1) = span(row(b[2]), row(b[0]), rows);
        let mut data = vec![f32::NAN; cols * rows];
        let mut got = 0;
        for k in 0..h.blocks.offsets.len() {
            let (br, bc) = h.blocks.corner(k);
            if br > r1 || br + h.blocks.bh <= r0 || bc > c1 || bc + h.blocks.bw <= c0 {
                continue;
            }
            let (off, len) = (h.blocks.offsets[k], h.blocks.lengths[k]);
            let stored = range(&url, off, off + len - 1, &tmp)?.ok_or_else(|| format!("{url}: gone between requests"))?;
            h.blocks.decode(k, &stored, &mut data).map_err(|e| format!("{url}: {e}"))?;
            total += len;
            got += 1;
        }
        println!("  {}: {cols} x {rows} posts, {got} of {} tiles of {} px read", tile_name(lat, lon), h.blocks.offsets.len(), h.blocks.bw);
        read.push(Cell { lat, lon, posts: Some((h, data)) });
    }
    println!("  read {} by HTTP Range", fetch::human_size(total));
    let (cols, rows) = (((g[2] - g[0]) / CELL).round() as usize, ((g[3] - g[1]) / CELL).round() as usize);
    let mut out = Raster::blank(cols, rows, (g[0], g[3]), CELL, -9999.0, Some(grid.epsg()));
    let mut gaps = 0;
    for r in 0..rows {
        for c in 0..cols {
            let (lat, lon) = grid.to_wgs84(g[0] + (c as f64 + 0.5) * CELL, g[3] - (r as f64 + 0.5) * CELL);
            let cell = read.iter().find(|k| (f64::from(k.lat)..f64::from(k.lat) + 1.0).contains(&lat) && (f64::from(k.lon)..f64::from(k.lon) + 1.0).contains(&lon));
            match cell.and_then(|k| k.height(lat, lon)) {
                Some(h) => out.data[r * cols + c] = h as f32,
                None => gaps += 1,
            }
        }
    }
    if gaps > 0 {
        return Err(format!("{gaps} cells without posts (a bug in the tile span)"));
    }
    println!("  resampled to {cols} x {rows} cells of {CELL} m on {}", grid.name());
    std::fs::write(part, out.write()).map_err(|e| format!("{}: {e}", part.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Files named by the cell's south-west corner, either side of zero;
    /// the column step by latitude band; the cells and tiles a box needs.
    #[test]
    fn names_cells_and_tiles() {
        assert_eq!(tile_url(46, 3), "https://copernicus-dem-30m.s3.amazonaws.com/Copernicus_DSM_COG_10_N46_00_E003_00_DEM/Copernicus_DSM_COG_10_N46_00_E003_00_DEM.tif");
        assert_eq!(tile_name(-24, -47), "Copernicus_DSM_COG_10_S24_00_W047_00_DEM");
        assert_eq!(tile_name(0, -1), "Copernicus_DSM_COG_10_N00_00_W001_00_DEM");
        assert_eq!((lon_step(46), lon_step(49), lon_step(50), lon_step(-51), lon_step(-50)), (1.0, 1.0, 1.5, 1.5, 1.0));
        // Magny-Cours: one cell, one tile (rows 469..512, columns 569..616
        // of N46 E003's first 1024).
        let mc = [46.8577, 3.1580, 46.8698, 3.1712];
        assert_eq!(cells(mc), vec![(46, 3)]);
        assert_eq!(tile_span((46, 3), mc), ([0, 0], [0, 0]));
        // A box across a whole degree: four cells, from the north-west.
        assert_eq!(cells([49.99, 5.99, 50.01, 6.01]), vec![(50, 5), (50, 6), (49, 5), (49, 6)]);
        // The Nurburgring: N50 E006 at 1.5 arc-seconds a column.
        let g = [352_000.0, 5_576_000.0, 355_000.0, 5_579_000.0];
        let b = bbox_of(Grid::Utm(32), g);
        assert_eq!(cells(b), vec![(50, 6)]);
        assert_eq!(tile_span((50, 6), b), ([2, 2], [2, 2]));
        assert_eq!(estimate(Grid::Utm(32), g), HEADER_BYTES + TILE_BYTES);
        assert_eq!(first_url(Grid::Utm(32), g), tile_url(50, 6));
    }
}
