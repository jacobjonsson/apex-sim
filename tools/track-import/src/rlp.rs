//! Rhineland-Palatinate's open geodata (APE-416): the Landesamt fur
//! Vermessung und Geobasisinformation's (LVermGeo) DGM1 (the ground) and
//! DOM1 (the surface), 1 m from airborne LiDAR, as GeoTIFF tiles of 1 x 1
//! km on ETRS89 / UTM 32N, heights above DHHN2016, under the Datenlizenz
//! Deutschland Namensnennung 2.0.
//!
//! The tiles are files, not answers to a box: `dgm1_32_353_5577_1_rp_2025.tif`
//! is the tile whose south-west corner is at E 353 km, N 5577 km, flown
//! in 2025. The year differs from tile to tile, so each tile's name is
//! read first from the download folder's index filtered to it (Apache's
//! `?P=` pattern: a 7 KB page instead of the whole folder's). The files
//! are LZW with the horizontal predictor on the floats (written by
//! LAStools), strips of 2 rows, -9999 where there is no data: about 1.5
//! MB a tile for the ground, 1.9 MB for the surface. `fetch` assembles
//! them like AHN4's tiles (`fetch::fetch_mosaic`), over the grid box
//! rounded out to whole kilometres ([`align`]).

use crate::fetch;
use std::process::Command;

/// The download folders' root.
pub const BASE: &str = "https://geobasis-rlp.de/data";
/// The products: the ground and the surface.
pub const DGM1: &str = "dgm1";
pub const DOM1: &str = "dom1";
/// Cell and tile side [m].
pub const CELL: f64 = 1.0;
pub const TILE: f64 = 1000.0;
/// Bytes a square metre as served (the Nurburgring's tiles: 1.5 and 1.9 MB).
pub const DGM1_BYTES_PER_M2: f64 = 1.6;
pub const DOM1_BYTES_PER_M2: f64 = 2.0;

/// The year the data was downloaded, which the attribution names.
pub const DOWNLOAD_YEAR: &str = "2026";
/// The attribution the licence asks for (the LVermGeo's form; "Daten
/// bearbeitet": the data are processed, resampled and cut).
pub const ATTRIBUTION: &str = "©GeoBasis-DE / LVermGeoRP (2026), dl-de/by-2-0, http://www.lvermgeo.rlp.de [Daten bearbeitet]";
pub const LICENCE: &str = "Datenlizenz Deutschland - Namensnennung - Version 2.0 (GeoBasis-DE / LVermGeoRP)";
pub const LICENCE_LINE: &str = "LVermGeo RLP DGM1 and DOM1 under the Datenlizenz Deutschland Namensnennung 2.0 (credit: ©GeoBasis-DE / LVermGeoRP (2026), dl-de/by-2-0)";
pub const CREDITS: &str = "Terrain and surface: LVermGeo RLP DGM1 and DOM1 (2025), 1 m, ©GeoBasis-DE / LVermGeoRP (2026), dl-de/by-2-0, http://www.lvermgeo.rlp.de [Daten bearbeitet].";
pub const SCENERY_CREDIT: [&str; 3] = [
    "Trees and building heights: LVermGeo RLP, DOM1 (surface) minus DGM1 (ground), 1 m, 2025.",
    "  ©GeoBasis-DE / LVermGeoRP (2026), dl-de/by-2-0, http://www.lvermgeo.rlp.de [Daten bearbeitet]",
    "  Datenlizenz Deutschland Namensnennung 2.0: https://www.govdata.de/dl-de/by-2-0",
];

/// A grid box [e0, n0, e1, n1] rounded out to whole tiles.
pub fn align([e0, n0, e1, n1]: [f64; 4]) -> [f64; 4] {
    let down = |v: f64| (v / TILE).floor() * TILE;
    let up = |v: f64| (v / TILE).ceil() * TILE;
    [down(e0), down(n0), up(e1), up(n1)]
}

/// The tile's name without the year: `dgm1_32_353_5577_1_rp_`.
fn stem(product: &str, e0: f64, n0: f64) -> String {
    format!("{product}_32_{:.0}_{:.0}_1_rp_", (e0 / TILE).floor(), (n0 / TILE).floor())
}

/// The download folder's index filtered to the tile whose south-west
/// corner is at (e0, n0) [m].
pub fn listing_url(product: &str, e0: f64, n0: f64) -> String {
    format!("{BASE}/{product}/current/tif/?P={}*.tif", stem(product, e0, n0))
}

/// The tile's file in an index page: the latest year's, if any.
pub fn file_in_listing(html: &str, product: &str, e0: f64, n0: f64) -> Option<String> {
    let stem = stem(product, e0, n0);
    let mut best: Option<String> = None;
    let mut rest = html;
    while let Some(at) = rest.find("href=\"") {
        rest = &rest[at + 6..];
        let Some(end) = rest.find('"') else { break };
        let name = &rest[..end];
        let year = name.strip_prefix(stem.as_str()).and_then(|y| y.strip_suffix(".tif"));
        if year.is_some_and(|y| y.len() == 4 && y.bytes().all(|b| b.is_ascii_digit())) && best.as_ref().is_none_or(|b| name > b.as_str()) {
            best = Some(name.to_string());
        }
        rest = &rest[end..];
    }
    best
}

/// The URL of a tile's file, found in the filtered index (each request
/// retried like a download).
pub fn resolve(product: &str, e0: f64, n0: f64) -> Result<String, String> {
    let url = listing_url(product, e0, n0);
    let mut page = String::new();
    fetch::with_backoff(
        fetch::ATTEMPTS,
        fetch::FIRST_WAIT,
        |_| {
            let out = match Command::new("curl")
                .args(["--silent", "--show-error", "--location", "--connect-timeout", "30", "--max-time", "120", "--user-agent", fetch::USER_AGENT, "--write-out", "\n%{http_code}", &url])
                .output()
            {
                Ok(o) => o,
                Err(e) => return fetch::Attempt::Fail(format!("could not run curl: {e}")),
            };
            let text = String::from_utf8_lossy(&out.stdout).into_owned();
            let (body, http) = text.rsplit_once('\n').unwrap_or(("", text.as_str()));
            let got = fetch::classify(out.status.code().unwrap_or(-1), http.trim().parse().unwrap_or(0));
            if got == fetch::Attempt::Ok {
                page = body.to_string();
            }
            got
        },
        |wait, why| {
            println!("  index: {why}; trying again in {} s", wait.as_secs());
            std::thread::sleep(wait);
        },
    )?;
    let name = file_in_listing(&page, product, e0, n0).ok_or_else(|| format!("no {}*.tif in the index ({url}): outside Rhineland-Palatinate?", stem(product, e0, n0)))?;
    Ok(format!("{BASE}/{product}/current/tif/{name}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The Nurburgring's tiles: named by their south-west corner in km,
    /// the latest year taken from the index; the box rounded out to them.
    #[test]
    fn names_tiles_from_the_index() {
        assert_eq!(align([352_400.0, 5_576_300.0, 354_100.0, 5_578_000.0]), [352_000.0, 5_576_000.0, 355_000.0, 5_578_000.0]);
        assert_eq!(listing_url(DGM1, 353_000.0, 5_577_000.0), "https://geobasis-rlp.de/data/dgm1/current/tif/?P=dgm1_32_353_5577_1_rp_*.tif");
        // As the server answers (cut down): the .tfw beside each, two years.
        let html = r#"<tr><td><a href="?C=N;O=D;P=dgm1_32_353_5577_1_rp_*.tif">Name</a></td></tr>
<tr><td><a href="/data/dgm1/current/">Parent Directory</a></td></tr>
<tr><td><a href="dgm1_32_353_5577_1_rp_2019.tif">dgm1_32_353_5577_1_rp_2019.tif</a></td></tr>
<tr><td><a href="dgm1_32_353_5577_1_rp_2025.tfw">dgm1_32_353_5577_1_rp_2025.tfw</a></td></tr>
<tr><td><a href="dgm1_32_353_5577_1_rp_2025.tif">dgm1_32_353_5577_1_rp_2025.tif</a></td></tr>
<tr><td><a href="dgm1_32_353_5578_1_rp_2026.tif">dgm1_32_353_5578_1_rp_2026.tif</a></td></tr>"#;
        assert_eq!(file_in_listing(html, DGM1, 353_000.0, 5_577_000.0).as_deref(), Some("dgm1_32_353_5577_1_rp_2025.tif"));
        assert_eq!(file_in_listing(html, DOM1, 353_000.0, 5_577_000.0), None);
        assert_eq!(file_in_listing(html, DGM1, 354_000.0, 5_577_000.0), None);
    }
}
