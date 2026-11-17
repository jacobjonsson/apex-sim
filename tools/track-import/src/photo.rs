//! Aerial photos for the asphalt edges (APE-316). The Dutch circuits have
//! no LiDAR intensity to find them in (AHN serves it only inside point
//! clouds), but PDOK serves the national aerial photos: 8 cm, RGB, on RD
//! New like the AHN terrain, CC BY 4.0, as JPEG only, at most 2500 x 2500
//! pixels a request.
//!
//! `fetch` asks the WMS for the photo over the circuit (the raceway ways'
//! extent plus [`MARGIN`]) at [`FETCH_CELL`], in tiles of [`TILE`] (2500
//! pixels), decodes each (`jpeg`), averages it down 2 x 2 to [`CELL`] and
//! assembles one RGB GeoTIFF (`geotiff::Photo`), [`file_name`] in the
//! recipe's raw folder. The build turns it into one band, [`asphaltness`],
//! in which the edge search (`build::intensity_edge`) finds the asphalt's
//! edges with this band's levels ([`TUNING`]) as it finds them in LiDAR
//! intensity.

use crate::build::EdgeTuning;
use crate::geotiff::Photo;
use crate::grid::Grid;
use crate::jpeg;
use std::path::Path;

/// PDOK's WMS of the national aerial photos (Beeldmateriaal Nederland).
pub const WMS: &str = "https://service.pdok.nl/hwh/luchtfotorgb/wms/v1_0";
/// The layer: the summer 2024 flight, 8 cm. (The 2025 and 2026 flights
/// were in early spring: dry, pale verges, little colour against the
/// asphalt.)
pub const LAYER: &str = "2024_orthoHR";
pub const YEAR: &str = "2024";
/// Pixel the photo is asked for at [m], and the largest request side [px].
pub const FETCH_CELL: f64 = 0.1;
pub const MAX_PX: usize = 2500;
/// Tile side [m]: MAX_PX pixels of FETCH_CELL.
pub const TILE: f64 = MAX_PX as f64 * FETCH_CELL;
/// Pixel it is kept at [m]: 2 x 2 of the fetched ones averaged.
pub const CELL: f64 = 0.2;
const DOWN: usize = 2;
/// Photo round the raceway ways' extent [m].
pub const MARGIN: f64 = 60.0;
/// The box is rounded out to this [m] (whole pixels at both cells).
const ROUND: f64 = 10.0;
/// JPEG bytes a square metre at FETCH_CELL: a 250 m tile of dunes and
/// track was 0.78 MB.
const BYTES_PER_M2: f64 = 12.5;

/// The photo's file in the recipe's raw folder.
pub fn file_name() -> String {
    format!("photo_{LAYER}.tif")
}

/// GetMap over an RD New box [e0, n0, e1, n1] at FETCH_CELL, as JPEG.
pub fn url([e0, n0, e1, n1]: [f64; 4]) -> String {
    let (w, h) = px([e0, n0, e1, n1]);
    format!("{WMS}?service=WMS&request=GetMap&version=1.3.0&layers={LAYER}&styles=&crs=EPSG:28992&bbox={e0:.1},{n0:.1},{e1:.1},{n1:.1}&width={w}&height={h}&format=image/jpeg")
}

/// A box's size in fetched pixels.
fn px(g: [f64; 4]) -> (usize, usize) {
    (((g[2] - g[0]) / FETCH_CELL).round() as usize, ((g[3] - g[1]) / FETCH_CELL).round() as usize)
}

/// The box round grid points (the raceway ways): their extent plus MARGIN,
/// rounded out to ROUND.
pub fn box_around(points: &[(f64, f64)]) -> Option<[f64; 4]> {
    if points.is_empty() {
        return None;
    }
    let lo = |f: fn(&(f64, f64)) -> f64| ((points.iter().map(f).fold(f64::INFINITY, f64::min) - MARGIN) / ROUND).floor() * ROUND;
    let hi = |f: fn(&(f64, f64)) -> f64| ((points.iter().map(f).fold(f64::NEG_INFINITY, f64::max) + MARGIN) / ROUND).ceil() * ROUND;
    Some([lo(|p| p.0), lo(|p| p.1), hi(|p| p.0), hi(|p| p.1)])
}

/// A box cut into tiles of at most TILE a side, west to east in rows from
/// the north: each [e0, n0, e1, n1].
pub fn tiles([e0, n0, e1, n1]: [f64; 4]) -> Vec<[f64; 4]> {
    let cuts = |a: f64, b: f64| {
        let n = ((b - a) / TILE - 1e-9).ceil().max(1.0) as usize;
        (0..n).map(move |k| (a + k as f64 * TILE, (a + (k + 1) as f64 * TILE).min(b)))
    };
    let mut out = Vec::new();
    for (s, n) in cuts(n0, n1).collect::<Vec<_>>().into_iter().rev() {
        for (w, e) in cuts(e0, e1) {
            out.push([w, s, e, n]);
        }
    }
    out
}

/// Rough download size of the box [bytes].
pub fn estimate(g: [f64; 4]) -> u64 {
    ((g[2] - g[0]) * (g[3] - g[1]) * BYTES_PER_M2) as u64
}

/// An empty photo over the box at CELL.
pub fn blank(g: [f64; 4], grid: Grid) -> Photo {
    let (cols, rows) = (((g[2] - g[0]) / CELL).round() as usize, ((g[3] - g[1]) / CELL).round() as usize);
    Photo::blank(cols, rows, (g[0], g[3]), CELL, Some(grid.epsg()))
}

/// Decodes one tile's JPEG and averages it into `photo` (2 x 2 pixels to
/// one).
pub fn place(photo: &mut Photo, tile: [f64; 4], jpeg_bytes: &[u8]) -> Result<(), String> {
    let img = jpeg::decode(jpeg_bytes)?;
    let (w, h) = px(tile);
    if (img.width, img.height) != (w, h) {
        return Err(format!("photo tile is {} x {} pixels, asked for {w} x {h}", img.width, img.height));
    }
    let c0 = ((tile[0] - photo.origin.0) / photo.pixel).round() as usize;
    let r0 = ((photo.origin.1 - tile[3]) / photo.pixel).round() as usize;
    let (cols, rows) = (w / DOWN, h / DOWN);
    if c0 + cols > photo.cols || r0 + rows > photo.rows {
        return Err(format!("photo tile E {:.0}..{:.0}, N {:.0}..{:.0} runs past the photo", tile[0], tile[2], tile[1], tile[3]));
    }
    for r in 0..rows {
        for c in 0..cols {
            let mut sum = [0u32; 3];
            for dy in 0..DOWN {
                for dx in 0..DOWN {
                    let k = 3 * ((DOWN * r + dy) * w + DOWN * c + dx);
                    for (s, &v) in sum.iter_mut().zip(&img.rgb[k..k + 3]) {
                        *s += u32::from(v);
                    }
                }
            }
            let k = 3 * ((r0 + r) * photo.cols + c0 + c);
            let n = (DOWN * DOWN) as u32;
            for (o, s) in photo.rgb[k..k + 3].iter_mut().zip(sum) {
                *o = ((s + n / 2) / n) as u8;
            }
        }
    }
    Ok(())
}

/// Asphalt-ness, inverted: low on asphalt, high on what borders it. Grey
/// and dark asphalt (and its shadows) are near-neutral, a little blue; the
/// verges are green or straw, sand is yellow, kerbs red (and white), lines
/// white. So: the warmth `(r + g) / 2 - b` scaled by the brightness (it
/// holds up in shadow, where every channel drops alike), plus how far the
/// brightness is above that of light asphalt (lines, kerbs, concrete).
///
/// At Zandvoort in the 2024 photo: asphalt 0-3, in sun or shade (shade is
/// bluer still); green verges 10-17, dry or worn ones 6-10; sand and straw
/// 15-30; white lines and kerbs 40-55. Shade on grass reads blue, like
/// asphalt: there the edge falls back to the mapped grass.
pub fn asphaltness([r, g, b]: [u8; 3]) -> f32 {
    let (r, g, b) = (f32::from(r), f32::from(g), f32::from(b));
    let y = 0.299 * r + 0.587 * g + 0.114 * b;
    let warm = (0.5 * (r + g) - b) / y.max(WARM_FLOOR) * WARM_SCALE;
    warm.max(0.0) + BRIGHT_SCALE * (y - BRIGHT_FROM).max(0.0)
}

/// `asphaltness`: below this brightness the warmth is not scaled up more
/// (dark noise); the warmth's scale; and the brightness term's.
const WARM_FLOOR: f32 = 50.0;
const WARM_SCALE: f32 = 100.0;
const BRIGHT_FROM: f32 = 200.0;
const BRIGHT_SCALE: f32 = 1.0;

/// The edge search's levels in the band (see `build::intensity_edge`):
/// asphalt reads up to `asphalt_max`; the verge at least `brighter_by`
/// more (the factor is no use on a band whose asphalt reads near zero).
/// Of the steps tried (4 to 16), 6 agrees best with the mapped grass edges
/// where both are found (half within 0.67 m, 80 % within 1.4 m) and still
/// takes the dull verges: 12 finds a third fewer sides, 16 a third as many.
pub const TUNING: EdgeTuning = EdgeTuning { asphalt_max: 12.0, brighter_factor: 1.0, brighter_by: 6.0 };

/// The band drawn white at this in `photo_band.png`.
pub const BAND_WHITE: f64 = 50.0;

/// The photo in `raw`, checked to be on `grid`.
pub fn read(raw: &Path, grid: Grid, recipe_path: &str) -> Result<Photo, String> {
    let path = raw.join(file_name());
    let bytes = std::fs::read(&path).map_err(|e| format!("{}: {e} (fetch it with: track-import fetch {recipe_path})", path.display()))?;
    let p = Photo::read(&bytes).map_err(|e| format!("{}: {e}", path.display()))?;
    if !p.epsg.is_some_and(|e| grid.is_epsg(e)) {
        return Err(format!("{}: expected {}, found EPSG {:?}", path.display(), grid.name(), p.epsg));
    }
    Ok(p)
}

/// The photo's licence, for the track library.
pub const LICENCE: &str = "Creative Commons Attribution 4.0 (Beeldmateriaal Nederland)";

/// The photo's credit in the track library.
pub fn credits() -> String {
    format!(" Asphalt edges: aerial photo Luchtfoto {YEAR} Ortho 8 cm RGB (c) Beeldmateriaal Nederland, via PDOK, CC BY 4.0.")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build::{EdgeSource, intensity_edge};

    /// The box round the raceway ways, its tiles (whole pixels, at most
    /// 2500 a side, covering it exactly) and their requests.
    #[test]
    fn box_tiles_and_requests() {
        let g = box_around(&[(97_231.4, 488_830.2), (98_217.9, 489_668.0)]).unwrap();
        assert_eq!(g, [97_170.0, 488_770.0, 98_280.0, 489_730.0]);
        assert!(box_around(&[]).is_none());
        let t = tiles(g);
        assert_eq!(t.len(), 5 * 4);
        assert_eq!(t[0], [97_170.0, 489_520.0, 97_420.0, 489_730.0]);
        assert_eq!(t[19], [98_170.0, 488_770.0, 98_280.0, 489_020.0]);
        let area: f64 = t.iter().map(|t| (t[2] - t[0]) * (t[3] - t[1])).sum();
        assert!((area - 1110.0 * 960.0).abs() < 1e-6);
        for t in &t {
            let (w, h) = px(*t);
            assert!(w <= MAX_PX && h <= MAX_PX && w % 2 == 0 && h % 2 == 0, "{t:?}: {w} x {h}");
        }
        assert_eq!(tiles([0.0, 0.0, 250.0, 250.0]).len(), 1);
        assert_eq!(
            url(t[0]),
            "https://service.pdok.nl/hwh/luchtfotorgb/wms/v1_0?service=WMS&request=GetMap&version=1.3.0&layers=2024_orthoHR&styles=&crs=EPSG:28992&bbox=97170.0,489520.0,97420.0,489730.0&width=2500&height=2100&format=image/jpeg"
        );
        // ~0.8 MB a full tile.
        assert!((10_000_000..20_000_000).contains(&estimate(g)), "{}", estimate(g));
        let p = blank(g, Grid::Rd);
        assert_eq!((p.cols, p.rows, p.origin, p.pixel, p.epsg), (5550, 4800, (97_170.0, 489_730.0), CELL, Some(28992)));
    }

    /// A real PDOK tile (the decoder's fixture: 40 x 60 at 0.1 m) placed
    /// into a photo at 0.2 m: each pixel the mean of 2 x 2; a tile of the
    /// wrong size or off the photo is refused.
    #[test]
    fn places_a_tile_averaged_down() {
        let bytes = include_bytes!("../testdata/pdok_2024_40x60.jpg");
        let img = jpeg::decode(bytes).unwrap();
        let tile = [97_627.0, 489_294.0, 97_631.0, 489_300.0];
        let mut p = blank([97_625.0, 489_290.0, 97_635.0, 489_300.0], Grid::Rd);
        place(&mut p, tile, bytes).unwrap();
        // Tile pixel (2c, 2r) lands on photo pixel (10 + c, r).
        for (c, r) in [(0, 0), (7, 13), (19, 29)] {
            for ch in 0..3 {
                let sum: u32 = [(0, 0), (1, 0), (0, 1), (1, 1)].iter().map(|(dx, dy)| u32::from(img.rgb[3 * ((2 * r + dy) * 40 + 2 * c + dx) + ch])).sum();
                assert_eq!(u32::from(p.rgb[3 * (r * p.cols + 10 + c) + ch]), (sum + 2) / 4);
            }
        }
        assert_eq!(&p.rgb[..3], &[0, 0, 0], "outside the tile: untouched");
        assert!(place(&mut p, [97_627.0, 489_294.0, 97_632.0, 489_300.0], bytes).unwrap_err().contains("asked for 50 x 60"));
        assert!(place(&mut p, [97_633.0, 489_294.0, 97_637.0, 489_300.0], bytes).unwrap_err().contains("runs past"));
    }

    /// The band on what the photo shows: asphalt (in sun and in shade) at
    /// most the tuning's asphalt level, everything that borders it at
    /// least its step above. Colours from the 2024 photo at Zandvoort.
    #[test]
    fn asphalt_reads_low_and_its_borders_high() {
        let low = TUNING.asphalt_max;
        // Asphalt mostly reads 0-2; the dull verge (146, 147, 134) is the
        // closest call.
        let high = 2.0 + TUNING.brighter_by;
        for asphalt in [[160, 164, 163], [150, 155, 151], [145, 149, 148], [78, 92, 108], [126, 133, 138], [171, 172, 174]] {
            assert!(f64::from(asphaltness(asphalt)) <= low.min(4.0), "asphalt {asphalt:?}: {}", asphaltness(asphalt));
        }
        for border in [[121, 139, 115], [146, 147, 134], [172, 163, 152], [220, 210, 190], [250, 250, 248], [149, 84, 72], [254, 235, 216]] {
            assert!(f64::from(asphaltness(border)) >= high, "border {border:?}: {}", asphaltness(border));
        }
        // The fixture's column across the edge of the main straight: the
        // verge (rows 8-24), the white line (26-29), the asphalt (32-59).
        let img = jpeg::decode(include_bytes!("../testdata/pdok_2024_40x60.jpg")).unwrap();
        let band = |row: usize| asphaltness(img.rgb[3 * (row * 40 + 20)..3 * (row * 40 + 20) + 3].try_into().unwrap());
        assert!((8..25).all(|r| f64::from(band(r)) > TUNING.brighter_by), "{:?}", (8..25).map(band).collect::<Vec<_>>());
        assert!((26..30).all(|r| band(r) > 20.0), "{:?}", (26..30).map(band).collect::<Vec<_>>());
        // The asphalt by the line takes a little of its colour (chroma is
        // stored at half resolution): under the step there, under 3 beyond.
        assert!((32..42).all(|r| f64::from(band(r)) < TUNING.brighter_by), "{:?}", (32..42).map(band).collect::<Vec<_>>());
        assert!((42..60).all(|r| band(r) < 3.0), "{:?}", (42..60).map(band).collect::<Vec<_>>());
    }

    /// The edge search with the photo's tuning on a made-up road: asphalt
    /// with some texture and a shadow across it, a white line from 5.3 m,
    /// a green verge from 5.5 m. The edge is the line's inner side; without
    /// the line, the verge's.
    #[test]
    fn finds_the_edge_in_the_band() {
        for line in [true, false] {
            let mut p = Photo::blank(150, 150, (0.0, 30.0), CELL, Some(28992));
            for r in 0..150 {
                for c in 0..150 {
                    let (x, y) = (c as f64 * CELL + 0.1, 30.0 - r as f64 * CELL - 0.1);
                    let d = y - 10.0;
                    let texture = ((c * 7 + r * 13) % 9) as u8;
                    let rgb = if d < 5.3 {
                        if (8.0..10.0).contains(&x) { [80, 94, 110] } else { [150 + texture, 154 + texture, 153 + texture] }
                    } else if d < 5.5 && line {
                        [250, 250, 248]
                    } else {
                        [121 + texture, 139 + texture, 115]
                    };
                    p.rgb[3 * (r * 150 + c)..3 * (r * 150 + c) + 3].copy_from_slice(&rgb);
                }
            }
            let band = [p.band(asphaltness)];
            let src = EdgeSource { rasters: &band, tuning: TUNING, what: "test" };
            for x in [5.0, 9.0, 20.0] {
                let e = intensity_edge((x, 10.0), (0.0, 1.0), &src).unwrap();
                assert!((e - 5.3).abs() < 0.2, "line {line}, x {x}: edge at {e}");
            }
        }
    }

    #[test]
    fn credits_name_the_year_and_licence() {
        assert!(credits().contains("Luchtfoto 2024") && credits().contains("CC BY 4.0"));
        assert_eq!(file_name(), "photo_2024_orthoHR.tif");
    }
}
