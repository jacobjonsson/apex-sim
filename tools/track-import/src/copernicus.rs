use crate::fetch;
use crate::geotiff::{Header, Raster};
use crate::grid::Grid;
use std::path::Path;
use std::process::Command;

pub const BUCKET: &str = "https://copernicus-dem-30m.s3.amazonaws.com";
pub const CELL: f64 = 10.0;
pub const HEADER_BYTES: u64 = 65_536;
const TILE_BYTES: u64 = 2_700_000;
const ROWS: f64 = 3600.0;
const TILE_PX: f64 = 1024.0;

pub const ATTRIBUTION: &str = "© DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved";
pub const CREDITS: &str = "Terrain: Copernicus DEM GLO-30, 1 arc-second (a surface model: woods and buildings are in it), resampled to 10 m, © DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved.";
pub const LICENCE: &str = "Copernicus DEM GLO-30 licence (free use worldwide, with the attribution in the credits)";
pub const LICENCE_LINE: &str = "Copernicus DEM GLO-30 from the AWS open-data bucket, free use with the attribution: © DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved";

pub fn tile_name(lat: i32, lon: i32) -> String {
    let ns = if lat < 0 { 'S' } else { 'N' };
    let ew = if lon < 0 { 'W' } else { 'E' };
    format!("Copernicus_DSM_COG_10_{ns}{:02}_00_{ew}{:03}_00_DEM", lat.unsigned_abs(), lon.unsigned_abs())
}

pub fn tile_url(lat: i32, lon: i32) -> String {
    let name = tile_name(lat, lon);
    format!("{BUCKET}/{name}/{name}.tif")
}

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

fn bbox_of(grid: Grid, g: [f64; 4]) -> [f64; 4] {
    let [s, w, n, e] = fetch::grid_to_bbox(grid, g);
    let pad = 2.0 * 10.0 / ROWS;
    [s - pad, w - pad, n + pad, e + pad]
}

pub fn cells([s, w, n, e]: [f64; 4]) -> Vec<(i32, i32)> {
    let mut out = Vec::new();
    for lat in (s.floor() as i32..=n.floor() as i32).rev() {
        for lon in w.floor() as i32..=e.floor() as i32 {
            out.push((lat, lon));
        }
    }
    out
}

fn tile_span((lat, lon): (i32, i32), [s, w, n, e]: [f64; 4]) -> ([usize; 2], [usize; 2]) {
    let step = lon_step(lat) / 3600.0;
    let (cols, rows) = ((1.0 / step).round(), ROWS);
    let row = |la: f64| ((f64::from(lat) + 1.0 - la) * ROWS).clamp(0.0, rows - 1.0);
    let col = |lo: f64| ((lo - f64::from(lon)) / step).clamp(0.0, cols - 1.0);
    let t = |v: f64| (v / TILE_PX).floor() as usize;
    ([t((row(n) - 1.0).max(0.0)), t((row(s) + 1.0).min(rows - 1.0))], [t((col(w) - 1.0).max(0.0)), t((col(e) + 1.0).min(cols - 1.0))])
}

pub fn first_url(grid: Grid, g: [f64; 4]) -> String {
    let (lat, lon) = cells(bbox_of(grid, g))[0];
    tile_url(lat, lon)
}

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

struct Cell {
    lat: i32,
    lon: i32,
    posts: Option<Posts>,
}

struct Posts {
    origin: (f64, f64),
    pixel: (f64, f64),
    cols: usize,
    rows: usize,
    data: Vec<f32>,
}

struct Cells(Vec<Cell>);

impl Cells {
    fn find(&self, lat: i32, lon: i32) -> Option<&Cell> {
        self.0.iter().find(|c| (c.lat, c.lon) == (lat, lon))
    }

    fn on_row(&self, k: i64, lon: f64) -> Option<f64> {
        let lat = i32::try_from((k - 1).div_euclid(3600)).ok()?;
        let lon0 = lon.floor() as i32;
        let post = |lon0: i32, row: i64, col: i64| -> Option<f64> {
            let Some(p) = &self.find(lat, lon0)?.posts else { return Some(0.0) };
            let (cols, rows) = (p.cols as i64, p.rows as i64);
            if !(0..rows).contains(&row) || !(0..cols).contains(&col) {
                return None;
            }
            Some(f64::from(p.data[(row * cols + col) as usize])).filter(|x| x.is_finite())
        };
        let Some(h) = &self.find(lat, lon0)?.posts else { return Some(0.0) };
        let row = ((h.origin.1 - k as f64 / ROWS) / h.pixel.1).round() as i64;
        let fx = ((lon - h.origin.0) / h.pixel.0).max(0.0);
        let c = fx.floor() as i64;
        let u = fx - c as f64;
        let a = post(lon0, row, c)?;
        if u == 0.0 {
            return Some(a);
        }
        let b = if c + 1 < h.cols as i64 { post(lon0, row, c + 1)? } else { post(lon0 + 1, row, 0)? };
        Some(a * (1.0 - u) + b * u)
    }

    fn height(&self, lat: f64, lon: f64) -> Option<f64> {
        let g = lat * ROWS;
        let k = g.floor();
        let v = g - k;
        let south = self.on_row(k as i64, lon)?;
        if v == 0.0 {
            return Some(south);
        }
        Some(south * (1.0 - v) + self.on_row(k as i64 + 1, lon)? * v)
    }
}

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
        read.push(Cell { lat, lon, posts: Some(Posts { origin: h.origin, pixel: h.pixel, cols, rows, data }) });
    }
    println!("  read {} by HTTP Range", fetch::human_size(total));
    let out = resample(&Cells(read), grid, g)?;
    println!("  resampled to {} x {} cells of {CELL} m on {}", out.cols, out.rows, grid.name());
    std::fs::write(part, out.write()).map_err(|e| format!("{}: {e}", part.display()))
}

fn resample(cells: &Cells, grid: Grid, g: [f64; 4]) -> Result<Raster, String> {
    let (cols, rows) = (((g[2] - g[0]) / CELL).round() as usize, ((g[3] - g[1]) / CELL).round() as usize);
    let mut out = Raster::blank(cols, rows, (g[0], g[3]), CELL, -9999.0, Some(grid.epsg()));
    let mut gaps = 0;
    for r in 0..rows {
        for c in 0..cols {
            let (lat, lon) = grid.to_wgs84(g[0] + (c as f64 + 0.5) * CELL, g[3] - (r as f64 + 0.5) * CELL);
            match cells.height(lat, lon) {
                Some(h) => out.data[r * cols + c] = h as f32,
                None => gaps += 1,
            }
        }
    }
    if gaps > 0 {
        return Err(format!("{gaps} cells without posts (a bug in the tile span)"));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_cells_and_tiles() {
        assert_eq!(tile_url(46, 3), "https://copernicus-dem-30m.s3.amazonaws.com/Copernicus_DSM_COG_10_N46_00_E003_00_DEM/Copernicus_DSM_COG_10_N46_00_E003_00_DEM.tif");
        assert_eq!(tile_name(-24, -47), "Copernicus_DSM_COG_10_S24_00_W047_00_DEM");
        assert_eq!(tile_name(0, -1), "Copernicus_DSM_COG_10_N00_00_W001_00_DEM");
        assert_eq!((lon_step(46), lon_step(49), lon_step(50), lon_step(-51), lon_step(-50)), (1.0, 1.0, 1.5, 1.5, 1.0));
        let mc = [46.8577, 3.1580, 46.8698, 3.1712];
        assert_eq!(cells(mc), vec![(46, 3)]);
        assert_eq!(tile_span((46, 3), mc), ([0, 0], [0, 0]));
        assert_eq!(cells([49.99, 5.99, 50.01, 6.01]), vec![(50, 5), (50, 6), (49, 5), (49, 6)]);
        let g = [352_000.0, 5_576_000.0, 355_000.0, 5_579_000.0];
        let b = bbox_of(Grid::Utm(32), g);
        assert_eq!(cells(b), vec![(50, 6)]);
        assert_eq!(tile_span((50, 6), b), ([2, 2], [2, 2]));
        assert_eq!(estimate(Grid::Utm(32), g), HEADER_BYTES + TILE_BYTES);
        assert_eq!(first_url(Grid::Utm(32), g), tile_url(50, 6));
    }

    #[test]
    fn heights_run_on_across_whole_degrees() {
        let plane = |lat: f64, lon: f64| 1000.0 * (lat - 49.0) + 100.0 * (lon - 6.0);
        let file = |lat: i32, lon: i32| {
            let (cols, rows) = (4, ROWS as usize);
            let (origin, pixel) = ((f64::from(lon), f64::from(lat) + 1.0), (0.25, 1.0 / ROWS));
            let data = (0..rows * cols).map(|k| plane(origin.1 - (k / cols) as f64 * pixel.1, origin.0 + (k % cols) as f64 * pixel.0) as f32).collect();
            Cell { lat, lon, posts: Some(Posts { origin, pixel, cols, rows, data }) }
        };
        let all = Cells(vec![file(50, 6), file(50, 7), file(49, 6), file(49, 7)]);
        let post = 1.0 / ROWS;
        for (lat, lon) in [(49.5, 6.5), (50.0 - 0.3 * post, 6.9), (50.0 + 0.3 * post, 6.99), (49.99999, 6.99999), (50.0, 7.0), (50.000_01, 7.000_01), (49.7, 6.875)] {
            let h = all.height(lat, lon).unwrap();
            assert!((h - plane(lat, lon)).abs() < 2e-3, "({lat}, {lon}): {h} against {}", plane(lat, lon));
        }
        let west = Cells(vec![file(50, 6), file(49, 6)]);
        assert!(west.height(49.5, 6.9).is_none() && west.height(49.5, 6.7).is_some());
        let sea = Cells(vec![Cell { lat: 49, lon: 6, posts: None }]);
        assert_eq!(sea.height(49.5, 6.5), Some(0.0));
    }
}
