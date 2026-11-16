//! Terrain from Wallonia's height profiles (APE-199).
//!
//! The Service public de Wallonie (SPW) serves its LiDAR terrain models
//! only as map pictures and as whole-province downloads (45 GB for Liège),
//! but its `GEOTRAITEMENT/Profil` geoprocessing service returns the heights
//! of its 1 m terrain model (Relief de la Wallonie, MNT 2013-2014) along
//! lines, at a chosen spacing, on whatever grid the lines are given in (the
//! server shifts the datum to Belgian Lambert 72 and back; checked against
//! a hand calculation to 2 mm and against the MNT's own pixel values).
//!
//! So the terrain is fetched as a grid of rows: one line per row of pixel
//! centres, sampled every `cell`, a batch of rows per request. Each answer
//! vertex is placed by its own easting and northing, not by its order, and
//! the result is written as a GeoTIFF the build reads like any other
//! terrain. The server fails a request of about 100 000 samples or more;
//! batches stay under [`MAX_SAMPLES`].

use crate::fetch::Attempt;
use crate::geotiff::Raster;
use crate::grid::Grid;
use crate::json::Json;
use std::ops::Range;

/// SPW's profile service.
pub const PROFIL: &str = "https://geoservices.wallonie.be/arcgis/rest/services/GEOTRAITEMENT/Profil/GPServer/Profil/execute";
/// Spacing of the samples, along and across the rows [m].
pub const CELL: f64 = 2.0;
/// Samples per request (the server fails at about 100 000).
pub const MAX_SAMPLES: usize = 50_000;
/// Bytes of JSON an answer spends per sample (a 40 x 1000 test: 2.36 MB).
pub const ANSWER_BYTES: f64 = 59.0;
/// No height here (outside Wallonia's survey).
pub const NODATA: f32 = -9999.0;
/// A vertex must land this close to a pixel centre [fraction of a cell].
const PLACE_TOLERANCE: f64 = 0.1;
/// The share of the grid allowed to have no height before the fetch fails.
const MAX_GAPS: f64 = 0.005;

/// Columns and rows of the grid over a box [e0, n0, e1, n1].
pub fn size([e0, n0, e1, n1]: [f64; 4], cell: f64) -> (usize, usize) {
    (((e1 - e0) / cell).round() as usize, ((n1 - n0) / cell).round() as usize)
}

/// The rows, in batches of whole rows of at most `max_samples` samples.
pub fn batches(cols: usize, rows: usize, max_samples: usize) -> Vec<Range<usize>> {
    let per = (max_samples / cols.max(1)).max(1);
    (0..rows).step_by(per).map(|r| r..(r + per).min(rows)).collect()
}

/// The `InputLineFeatures` of one request: a line per row through the
/// row's pixel centres, west to east, on `grid`.
pub fn request(grid: Grid, g: [f64; 4], cell: f64, rows: Range<usize>) -> String {
    let wkid = epsg(grid);
    let (x0, x1) = (g[0] + 0.5 * cell, g[2] - 0.5 * cell);
    let features: Vec<String> = rows
        .enumerate()
        .map(|(k, r)| {
            let y = g[3] - (r as f64 + 0.5) * cell;
            format!(r#"{{"geometry":{{"paths":[[[{x0:.2},{y:.2}],[{x1:.2},{y:.2}]]]}},"attributes":{{"OID":{}}}}}"#, k + 1)
        })
        .collect();
    format!(
        r#"{{"geometryType":"esriGeometryPolyline","spatialReference":{{"wkid":{wkid}}},"fields":[{{"name":"OID","type":"esriFieldTypeOID","alias":"OID"}}],"features":[{}]}}"#,
        features.join(",")
    )
}

/// The other form fields of a request: the 1 m model, the spacing, heights
/// on the vertices, JSON.
pub fn form(cell: f64) -> Vec<String> {
    ["DEMResolution=1m".into(), format!("MaximumSampleDistance={cell}"), "MaximumSampleDistanceUnits=Meters".into(), "returnZ=true".into(), "f=json".into()].into()
}

/// The EPSG code the request's lines are given in.
fn epsg(grid: Grid) -> u32 {
    match grid {
        Grid::Osgb => 27700,
        Grid::Utm(z) => 32600 + u32::from(z),
        Grid::Rd => 28992,
    }
}

/// Places an answer's vertices into `data` (the whole grid, row-major from
/// the north-west), each by its own position. Returns how many it placed.
/// A server error is worth retrying (it says no more than "Unable to
/// complete operation" when busy); an answer that does not fit the grid
/// is not.
pub fn place(answer: &str, g: [f64; 4], cell: f64, rows: Range<usize>, data: &mut [f32]) -> Result<usize, Attempt> {
    let (cols, all_rows) = size(g, cell);
    let root = Json::parse(answer).map_err(|e| Attempt::Retry(format!("profile answer is not JSON ({e})")))?;
    if let Some(err) = root.get("error") {
        let msg = err.get("message").and_then(Json::as_str).unwrap_or("no message");
        return Err(Attempt::Retry(format!("profile service: {msg}")));
    }
    let features = root
        .get("results")
        .and_then(Json::as_array)
        .and_then(|r| r.first())
        .and_then(|r| r.get("value"))
        .and_then(|v| v.get("features"))
        .and_then(Json::as_array)
        .ok_or_else(|| Attempt::Fail("profile answer has no results.value.features".into()))?;
    let mut placed = 0;
    for f in features {
        let paths = f.get("geometry").and_then(|g| g.get("paths")).and_then(Json::as_array).unwrap_or(&[]);
        for v in paths.iter().filter_map(Json::as_array).flatten() {
            let xyz: Vec<f64> = v.as_array().unwrap_or(&[]).iter().filter_map(Json::as_f64).collect();
            let [x, y, z] = xyz[..] else {
                return Err(Attempt::Fail("profile vertex without a height (returnZ ignored?)".into()));
            };
            let (fc, fr) = ((x - g[0]) / cell - 0.5, (g[3] - y) / cell - 0.5);
            let (c, r) = (fc.round(), fr.round());
            if (fc - c).abs() > PLACE_TOLERANCE || (fr - r).abs() > PLACE_TOLERANCE {
                return Err(Attempt::Fail(format!("profile vertex at E {x:.2}, N {y:.2} is off the {cell} m grid")));
            }
            let (c, r) = (c as usize, r as usize);
            if c >= cols || r >= all_rows || !rows.contains(&r) {
                return Err(Attempt::Fail(format!("profile vertex at E {x:.2}, N {y:.2} is outside the rows asked for")));
            }
            if z.is_finite() && z > -1000.0 {
                data[r * cols + c] = z as f32;
                placed += 1;
            }
        }
    }
    Ok(placed)
}

/// The finished grid as a raster, after checking the gaps.
pub fn raster(grid: Grid, g: [f64; 4], cell: f64, data: Vec<f32>) -> Result<Raster, String> {
    let (cols, rows) = size(g, cell);
    let gaps = data.iter().filter(|&&v| v == NODATA).count();
    if gaps as f64 > MAX_GAPS * data.len() as f64 {
        return Err(format!("{gaps} of {} samples have no height (outside the survey?)", data.len()));
    }
    Ok(Raster { cols, rows, origin: (g[0], g[3]), pixel: (cell, cell), data, nodata: Some(NODATA), epsg: Some(epsg(grid)) })
}

#[cfg(test)]
mod tests {
    use super::*;

    const G: [f64; 4] = [700_000.0, 5_590_000.0, 700_010.0, 5_590_006.0];

    #[test]
    fn rows_in_batches_under_the_cap() {
        assert_eq!(size(G, 2.0), (5, 3));
        assert_eq!(batches(1000, 125, 50_000), vec![0..50, 50..100, 100..125]);
        // A row longer than the cap still goes, alone.
        assert_eq!(batches(60_000, 2, 50_000), vec![0..1, 1..2]);
    }

    #[test]
    fn request_lines_run_through_pixel_centres() {
        let q = request(Grid::Utm(31), G, 2.0, 1..3);
        assert!(q.contains(r#""spatialReference":{"wkid":32631}"#), "{q}");
        assert!(q.contains("[[[700001.00,5590003.00],[700009.00,5590003.00]]]"), "{q}");
        assert!(q.contains("[[[700001.00,5590001.00],[700009.00,5590001.00]]]"), "{q}");
        assert!(!q.contains("5590005.00"), "row 0 not asked for: {q}");
        assert!(Json::parse(&q).is_ok());
    }

    /// The server's answer, vertices placed by position (here the rows come
    /// back in reverse order and with the reprojection's sub-millimetre
    /// noise); an error is retried, an off-grid vertex is not.
    #[test]
    fn places_vertices_by_position() {
        let mut data = vec![NODATA; 15];
        let row = |y: f64, z0: f64| {
            (0..5).map(|c| format!("[{},{},{}]", 700_001.0 + 2.0 * c as f64 - 0.0004, y + 0.0005, z0 + c as f64)).collect::<Vec<_>>().join(",")
        };
        let answer = format!(
            r#"{{"results":[{{"paramName":"OutputProfile","value":{{"hasZ":true,"features":[{{"attributes":{{"OBJECTID":2}},"geometry":{{"hasZ":true,"paths":[[{}]]}}}},{{"attributes":{{"OBJECTID":1}},"geometry":{{"hasZ":true,"paths":[[{}]]}}}}]}}}}]}}"#,
            row(5_590_001.0, 380.0),
            row(5_590_003.0, 370.0)
        );
        assert_eq!(place(&answer, G, 2.0, 1..3, &mut data), Ok(10));
        assert_eq!(&data[5..10], &[370.0, 371.0, 372.0, 373.0, 374.0]);
        assert_eq!(&data[10..15], &[380.0, 381.0, 382.0, 383.0, 384.0]);
        assert!(data[..5].iter().all(|&v| v == NODATA));

        let busy = r#"{"error":{"code":400,"message":"Unable to complete operation.","details":["Error executing tool. Profil"]}}"#;
        assert!(matches!(place(busy, G, 2.0, 0..3, &mut data), Err(Attempt::Retry(_))));
        let off = r#"{"results":[{"value":{"features":[{"geometry":{"paths":[[[700001.7,5590005.0,1.0]]]}}]}}]}"#;
        assert!(matches!(place(off, G, 2.0, 0..3, &mut data), Err(Attempt::Fail(_))));
        // Row 0 was not asked for in this request.
        let other = r#"{"results":[{"value":{"features":[{"geometry":{"paths":[[[700001.0,5590005.0,1.0]]]}}]}}]}"#;
        assert!(matches!(place(other, G, 2.0, 1..3, &mut data), Err(Attempt::Fail(_))));
    }

    #[test]
    fn raster_refuses_a_grid_with_holes() {
        assert!(raster(Grid::Utm(31), G, 2.0, vec![NODATA; 15]).is_err());
        let r = raster(Grid::Utm(31), G, 2.0, vec![400.0; 15]).unwrap();
        assert_eq!((r.cols, r.rows, r.origin, r.epsg), (5, 3, (700_000.0, 5_590_006.0), Some(32631)));
        assert_eq!(r.sample(700_001.0, 5_590_005.0), Some(400.0));
    }
}
