//! Aerial photos for the asphalt edges (APE-316). The Dutch circuits have
//! no LiDAR intensity to find them in (AHN serves it only inside point
//! clouds), but PDOK serves the national aerial photos: 8 cm, RGB, on RD
//! New like the AHN terrain, CC BY 4.0, as JPEG only, at most 2500 x 2500
//! pixels a request. The French ones (APE-416) have IGN's BD ORTHO, 20 cm,
//! from the Geoplateforme's WMS-R on UTM 31N like IGN's LiDAR HD terrain,
//! Licence Ouverte Etalab 2.0. Rhineland-Palatinate's (APE-416) the
//! LVermGeo's DOP20, 20 cm, from the state's WMS on ETRS89 / UTM 32N,
//! Datenlizenz Deutschland Namensnennung 2.0. Which photo a recipe gets
//! follows its terrain source ([`Service::of`]; a worldwide one takes the
//! national one's where it has the same grid).

//!
//! `fetch` asks the WMS for the photo over the circuit (the raceway ways'
//! extent plus [`MARGIN`]) at the service's fetch cell, in tiles of
//! [`MAX_PX`] pixels, decodes each (`jpeg`), averages it down to [`CELL`]
//! (PDOK's 0.1 m 2 x 2; IGN's comes at 0.2 m) and assembles one RGB
//! GeoTIFF (`geotiff::Photo`), [`Service::file_name`] in the recipe's raw
//! folder. The build turns it into one band, [`asphaltness`], in which the
//! edge search (`build::intensity_edge`) finds the asphalt's edges with
//! the service's levels ([`TUNING`], [`IGN_TUNING`]) as it finds them in
//! LiDAR intensity.

use crate::build::EdgeTuning;
use crate::geotiff::Photo;
use crate::grid::Grid;
use crate::jpeg;
use crate::terrain;
use std::path::Path;

/// Who serves the aerial photo: one per terrain source that has one
/// (`terrain::Source::photo`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Service {
    /// The Netherlands: PDOK's national aerial photos (Beeldmateriaal
    /// Nederland), 8 cm, on RD New, CC BY 4.0 (with AHN4).
    Pdok,
    /// France: IGN's BD ORTHO (ORTHO HR, the latest mosaic: 20 cm), from
    /// the Geoplateforme's WMS-R, reprojected on the server to WGS84 /
    /// UTM 31N, Licence Ouverte Etalab 2.0 (with IGN LiDAR HD, APE-416).
    Ign,
    /// Rhineland-Palatinate: the LVermGeo's DOP20, 20 cm, from the state's
    /// WMS on ETRS89 / UTM 32N, Datenlizenz Deutschland Namensnennung 2.0
    /// (with its DGM1 and DOM1, APE-416).
    Rlp,
}

/// PDOK's WMS of the national aerial photos (Beeldmateriaal Nederland).
pub const WMS: &str = "https://service.pdok.nl/hwh/luchtfotorgb/wms/v1_0";
/// The layer: the summer 2024 flight, 8 cm. (The 2025 and 2026 flights
/// were in early spring: dry, pale verges, little colour against the
/// asphalt.)
pub const LAYER: &str = "2024_orthoHR";
pub const YEAR: &str = "2024";
/// IGN's Geoplateforme WMS (raster, any CRS asked for) and its latest
/// orthophoto mosaic. At Magny-Cours (the Nievre) that is BD ORTHO 2023,
/// 20 cm, flown on 10 and 15 September 2023 (the mosaic graph,
/// `ORTHOIMAGERY.ORTHOPHOTOS.GRAPHE-MOSAIQUAGE:graphe_bdortho` on the
/// Geoplateforme's WFS).
pub const IGN_WMS: &str = "https://data.geopf.fr/wms-r";
pub const IGN_LAYER: &str = "ORTHOIMAGERY.ORTHOPHOTOS";
/// Rhineland-Palatinate's WMS of its digital orthophotos, 20 cm (the
/// Nurburgring's flown in summer 2023), and the layer.
pub const RLP_WMS: &str = "https://geo4.service24.rlp.de/wms/rp_dop20.fcgi";
pub const RLP_LAYER: &str = "rp_dop20";
/// The largest request side [px] (PDOK's cap; IGN's is 5010, kept to the
/// same for tiles of about a megabyte).
pub const MAX_PX: usize = 2500;
/// Pixel it is kept at [m].
pub const CELL: f64 = 0.2;
/// Photo round the raceway ways' extent [m].
pub const MARGIN: f64 = 60.0;
/// The box is rounded out to this [m] (whole pixels at both cells).
const ROUND: f64 = 10.0;

impl Service {
    /// The photo served with a terrain source (PDOK's for a source without
    /// one: `recipe::load_recipe` refuses `photo` there).
    pub fn of(src: terrain::Source) -> Self {
        src.photo().unwrap_or(Self::Pdok)
    }

    /// Its WMS, layer and the CRS asked for.
    fn wms(self) -> (&'static str, &'static str, u32) {
        match self {
            Self::Pdok => (WMS, LAYER, 28992),
            Self::Ign => (IGN_WMS, IGN_LAYER, 32631),
            Self::Rlp => (RLP_WMS, RLP_LAYER, 25832),
        }
    }

    /// The EPSG code of the CRS it is asked for in (the terrain's grid).
    pub fn crs(self) -> u32 {
        self.wms().2
    }

    /// Pixel the photo is asked for at [m]: PDOK's 8 cm at 0.1 m (then
    /// averaged 2 x 2 to CELL), IGN's at its own 0.2 m.
    pub fn fetch_cell(self) -> f64 {
        match self {
            Self::Pdok => 0.1,
            Self::Ign | Self::Rlp => 0.2,
        }
    }

    /// Fetched pixels to a kept one, a side.
    fn down(self) -> usize {
        (CELL / self.fetch_cell()).round() as usize
    }

    /// Tile side [m]: MAX_PX pixels at the fetch cell.
    pub fn tile(self) -> f64 {
        MAX_PX as f64 * self.fetch_cell()
    }

    /// JPEG bytes a square metre at the fetch cell: a 250 m PDOK tile of
    /// dunes and track was 0.78 MB; a 500 m IGN tile over Magny-Cours'
    /// paddock 0.9 MB; a 500 m RLP tile over the Nurburgring's Mercedes
    /// Arena 1.25 MB.
    fn bytes_per_m2(self) -> f64 {
        match self {
            Self::Pdok => 12.5,
            Self::Ign => 4.0,
            Self::Rlp => 5.0,
        }
    }

    /// The photo's file in the recipe's raw folder.
    pub fn file_name(self) -> String {
        format!("photo_{}.tif", self.wms().1)
    }

    /// GetMap over a box [e0, n0, e1, n1] on its CRS at the fetch cell, as
    /// JPEG.
    pub fn url(self, [e0, n0, e1, n1]: [f64; 4]) -> String {
        let (wms, layer, crs) = self.wms();
        let (w, h) = self.px([e0, n0, e1, n1]);
        format!("{wms}?service=WMS&request=GetMap&version=1.3.0&layers={layer}&styles=&crs=EPSG:{crs}&bbox={e0:.1},{n0:.1},{e1:.1},{n1:.1}&width={w}&height={h}&format=image/jpeg")
    }

    /// A box's size in fetched pixels.
    fn px(self, g: [f64; 4]) -> (usize, usize) {
        let cell = self.fetch_cell();
        (((g[2] - g[0]) / cell).round() as usize, ((g[3] - g[1]) / cell).round() as usize)
    }

    /// A box cut into tiles of at most `tile` a side, west to east in rows
    /// from the north: each [e0, n0, e1, n1].
    pub fn tiles(self, [e0, n0, e1, n1]: [f64; 4]) -> Vec<[f64; 4]> {
        let tile = self.tile();
        let cuts = |a: f64, b: f64| {
            let n = ((b - a) / tile - 1e-9).ceil().max(1.0) as usize;
            (0..n).map(move |k| (a + k as f64 * tile, (a + (k + 1) as f64 * tile).min(b)))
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
    pub fn estimate(self, g: [f64; 4]) -> u64 {
        ((g[2] - g[0]) * (g[3] - g[1]) * self.bytes_per_m2()) as u64
    }

    /// What `fetch` lists it as.
    pub fn what(self) -> &'static str {
        match self {
            Self::Pdok => "aerial photo (PDOK Luchtfoto 8 cm RGB, JPEG tiles assembled into an RGB GeoTIFF)",
            Self::Ign => "aerial photo (IGN BD ORTHO 20 cm RGB, JPEG tiles assembled into an RGB GeoTIFF)",
            Self::Rlp => "aerial photo (LVermGeo RLP DOP20 20 cm RGB, JPEG tiles assembled into an RGB GeoTIFF)",
        }
    }

    /// Decodes one tile's JPEG and places it into `photo`, averaged down
    /// to CELL (PDOK's 2 x 2 pixels to one; IGN's as they come).
    pub fn place(self, photo: &mut Photo, tile: [f64; 4], jpeg_bytes: &[u8]) -> Result<(), String> {
        let img = jpeg::decode(jpeg_bytes)?;
        let (w, h) = self.px(tile);
        if (img.width, img.height) != (w, h) {
            return Err(format!("photo tile is {} x {} pixels, asked for {w} x {h}", img.width, img.height));
        }
        let down = self.down();
        let c0 = ((tile[0] - photo.origin.0) / photo.pixel).round() as usize;
        let r0 = ((photo.origin.1 - tile[3]) / photo.pixel).round() as usize;
        let (cols, rows) = (w / down, h / down);
        if c0 + cols > photo.cols || r0 + rows > photo.rows {
            return Err(format!("photo tile E {:.0}..{:.0}, N {:.0}..{:.0} runs past the photo", tile[0], tile[2], tile[1], tile[3]));
        }
        let n = (down * down) as u32;
        for r in 0..rows {
            for c in 0..cols {
                let mut sum = [0u32; 3];
                for dy in 0..down {
                    for dx in 0..down {
                        let k = 3 * ((down * r + dy) * w + down * c + dx);
                        for (s, &v) in sum.iter_mut().zip(&img.rgb[k..k + 3]) {
                            *s += u32::from(v);
                        }
                    }
                }
                let k = 3 * ((r0 + r) * photo.cols + c0 + c);
                for (o, s) in photo.rgb[k..k + 3].iter_mut().zip(sum) {
                    *o = ((s + n / 2) / n) as u8;
                }
            }
        }
        Ok(())
    }

    /// The edge search's levels in the asphalt-ness band.
    pub fn tuning(self) -> EdgeTuning {
        match self {
            Self::Pdok => TUNING,
            Self::Ign => IGN_TUNING,
            Self::Rlp => RLP_TUNING,
        }
    }

    /// The photo's licence, for the track library.
    pub fn licence(self) -> &'static str {
        match self {
            Self::Pdok => LICENCE,
            Self::Ign => "Licence Ouverte / Open Licence 2.0 (Etalab; IGN)",
            Self::Rlp => crate::rlp::LICENCE,
        }
    }

    /// The licence line `fetch` prints.
    pub fn licence_line(self) -> &'static str {
        match self {
            Self::Pdok => "aerial photo (c) Beeldmateriaal Nederland via PDOK, CC BY 4.0",
            Self::Ign => "aerial photo IGN BD ORTHO via the Geoplateforme under the Licence Ouverte Etalab 2.0 (credit: IGN)",
            Self::Rlp => "aerial photo LVermGeo RLP DOP20 under the Datenlizenz Deutschland Namensnennung 2.0 (credit: GeoBasis-DE / LVermGeoRP)",
        }
    }

    /// The photo's credit in the track library.
    pub fn credits(self) -> String {
        match self {
            Self::Pdok => format!(" Asphalt edges: aerial photo Luchtfoto {YEAR} Ortho 8 cm RGB (c) Beeldmateriaal Nederland, via PDOK, CC BY 4.0."),
            Self::Ign => " Asphalt edges: aerial photo IGN BD ORTHO 2023, 20 cm RGB, via the Geoplateforme, Licence Ouverte Etalab 2.0.".into(),
            Self::Rlp => format!(" Asphalt edges: aerial photo DOP20 (2023), 20 cm RGB, {}.", crate::rlp::ATTRIBUTION),
        }
    }
}

/// The photo's file for a terrain source, in the recipe's raw folder.
pub fn file_name_for(src: terrain::Source) -> String {
    Service::of(src).file_name()
}

/// PDOK's photo's file (what callers that know only Zandvoort's ask for;
/// `file_name_for` names any source's).
pub fn file_name() -> String {
    Service::Pdok.file_name()
}

/// The edge search's levels for a terrain source's photo.
pub fn tuning(src: terrain::Source) -> EdgeTuning {
    Service::of(src).tuning()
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

/// An empty photo over the box at CELL.
pub fn blank(g: [f64; 4], grid: Grid) -> Photo {
    let (cols, rows) = (((g[2] - g[0]) / CELL).round() as usize, ((g[3] - g[1]) / CELL).round() as usize);
    Photo::blank(cols, rows, (g[0], g[3]), CELL, Some(grid.epsg()))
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

/// The same levels for IGN's band (`asphaltness_ign`): asphalt reads 0-3
/// there too, its borders 8 and up.
pub const IGN_TUNING: EdgeTuning = TUNING;

/// Rhineland-Palatinate's DOP20 is as saturated as PDOK's (summer 2023 at
/// the Nurburgring: green verges, sand-coloured gravel, red and white
/// kerbs, bright lines): PDOK's band and levels, until its band says
/// otherwise.
pub const RLP_TUNING: EdgeTuning = TUNING;


/// Asphalt-ness for IGN's BD ORTHO (APE-416). Its colours are duller than
/// PDOK's (the 2023 photo of Magny-Cours, flown in a dry September): the
/// asphalt is dark and a little blue, (75..105, 85..110, 95..115); the
/// white lines and kerbs' white only 150..200 bright (PDOK's band starts
/// counting brightness at 200: the lines read as asphalt); the dry verges
/// and the gravel straw-grey and barely warm, (115..150, 115..150,
/// 105..135); the painted run-off green or blue, (86, 151, 145). So: the
/// same warmth, plus the brightness above the lightest asphalt's
/// ([`IGN_BRIGHT_FROM`]) at half weight, plus the colourfulness beyond
/// asphalt's slight blue ([`IGN_CHROMA_FROM`]): asphalt 0-1, asphalt
/// run-off and shade 0, dry verges 9-25, white lines 20-45, kerbs 25-60,
/// painted run-off 20-40.
pub fn asphaltness_ign([r, g, b]: [u8; 3]) -> f32 {
    let warm_bright = asphaltness([r, g, b]);
    let (rf, gf, bf) = (f32::from(r), f32::from(g), f32::from(b));
    let y = 0.299 * rf + 0.587 * gf + 0.114 * bf;
    let chroma = f32::from(r.max(g).max(b) - r.min(g).min(b));
    warm_bright + IGN_BRIGHT_SCALE * (y - IGN_BRIGHT_FROM).max(0.0) + IGN_CHROMA_SCALE * (chroma - IGN_CHROMA_FROM).max(0.0)
}

/// `asphaltness_ign`: the lightest asphalt's brightness, and the scale above
/// it; the most colour asphalt shows (the run-off's bluest), and the scale
/// beyond it.
const IGN_BRIGHT_FROM: f32 = 112.0;
const IGN_BRIGHT_SCALE: f32 = 0.5;
const IGN_CHROMA_FROM: f32 = 32.0;
const IGN_CHROMA_SCALE: f32 = 0.5;

impl Service {
    /// The colours its kerbs' paint and white read as (`kerbs`): PDOK's
    /// levels (IGN's paler kerbs are partly missed with them), and
    /// Rhineland-Palatinate's own.
    pub fn kerb_levels(self) -> crate::kerbs::Levels {
        match self {
            Self::Pdok | Self::Ign => crate::kerbs::PDOK_LEVELS,
            Self::Rlp => crate::kerbs::RLP_LEVELS,
        }
    }

    /// The service's asphalt-ness band.
    pub fn asphaltness(self) -> fn([u8; 3]) -> f32 {
        match self {
            Self::Pdok | Self::Rlp => asphaltness,
            Self::Ign => asphaltness_ign,
        }
    }
}

/// The band drawn white at this in `photo_band.png`.
pub const BAND_WHITE: f64 = 50.0;

/// The photo of the terrain source's service in `raw`, checked to be on
/// the source's grid.
pub fn read(raw: &Path, src: terrain::Source, recipe_path: &str) -> Result<Photo, String> {
    let grid = src.grid();
    let path = raw.join(file_name_for(src));
    let bytes = std::fs::read(&path).map_err(|e| format!("{}: {e} (fetch it with: track-editor fetch {recipe_path})", path.display()))?;
    let p = Photo::read(&bytes).map_err(|e| format!("{}: {e}", path.display()))?;
    if !p.epsg.is_some_and(|e| grid.is_epsg(e)) {
        return Err(format!("{}: expected {}, found EPSG {:?}", path.display(), grid.name(), p.epsg));
    }
    Ok(p)
}

/// PDOK's photo's licence, for the track library.
pub const LICENCE: &str = "Creative Commons Attribution 4.0 (Beeldmateriaal Nederland)";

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
        let pdok = Service::Pdok;
        let t = pdok.tiles(g);
        assert_eq!(t.len(), 5 * 4);
        assert_eq!(t[0], [97_170.0, 489_520.0, 97_420.0, 489_730.0]);
        assert_eq!(t[19], [98_170.0, 488_770.0, 98_280.0, 489_020.0]);
        let area: f64 = t.iter().map(|t| (t[2] - t[0]) * (t[3] - t[1])).sum();
        assert!((area - 1110.0 * 960.0).abs() < 1e-6);
        for t in &t {
            let (w, h) = pdok.px(*t);
            assert!(w <= MAX_PX && h <= MAX_PX && w % 2 == 0 && h % 2 == 0, "{t:?}: {w} x {h}");
        }
        assert_eq!(pdok.tiles([0.0, 0.0, 250.0, 250.0]).len(), 1);
        assert_eq!(
            pdok.url(t[0]),
            "https://service.pdok.nl/hwh/luchtfotorgb/wms/v1_0?service=WMS&request=GetMap&version=1.3.0&layers=2024_orthoHR&styles=&crs=EPSG:28992&bbox=97170.0,489520.0,97420.0,489730.0&width=2500&height=2100&format=image/jpeg"
        );
        // ~0.8 MB a full tile.
        assert!((10_000_000..20_000_000).contains(&pdok.estimate(g)), "{}", pdok.estimate(g));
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
        Service::Pdok.place(&mut p, tile, bytes).unwrap();
        // Tile pixel (2c, 2r) lands on photo pixel (10 + c, r).
        for (c, r) in [(0, 0), (7, 13), (19, 29)] {
            for ch in 0..3 {
                let sum: u32 = [(0, 0), (1, 0), (0, 1), (1, 1)].iter().map(|(dx, dy)| u32::from(img.rgb[3 * ((2 * r + dy) * 40 + 2 * c + dx) + ch])).sum();
                assert_eq!(u32::from(p.rgb[3 * (r * p.cols + 10 + c) + ch]), (sum + 2) / 4);
            }
        }
        assert_eq!(&p.rgb[..3], &[0, 0, 0], "outside the tile: untouched");
        assert!(Service::Pdok.place(&mut p, [97_627.0, 489_294.0, 97_632.0, 489_300.0], bytes).unwrap_err().contains("asked for 50 x 60"));
        assert!(Service::Pdok.place(&mut p, [97_633.0, 489_294.0, 97_637.0, 489_300.0], bytes).unwrap_err().contains("runs past"));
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
        let pdok = Service::Pdok.credits();
        assert!(pdok.contains("Luchtfoto 2024") && pdok.contains("CC BY 4.0"));
        assert_eq!((file_name(), file_name_for(terrain::Source::Ahn4)), ("photo_2024_orthoHR.tif".to_string(), "photo_2024_orthoHR.tif".to_string()));
        let ign = Service::Ign.credits();
        assert!(ign.contains("IGN BD ORTHO 2023") && ign.contains("Etalab 2.0"), "{ign}");
        assert_eq!(file_name_for(terrain::Source::IgnLidarHd), "photo_ORTHOIMAGERY.ORTHOPHOTOS.tif");
        assert_eq!((Service::of(terrain::Source::Ahn4), Service::of(terrain::Source::IgnLidarHd)), (Service::Pdok, Service::Ign));
    }

    /// IGN's band on colours sampled across Magny-Cours in the 2023 photo:
    /// asphalt (track, paved run-off, light patches) at most 1, everything
    /// bordering it (white lines dimmer than PDOK's, kerbs, dry verges,
    /// gravel, the green and blue painted run-off) at least 2 + the step.
    /// PDOK's band reads the dim lines and paint as asphalt.
    #[test]
    fn ign_asphalt_reads_low_and_its_borders_high() {
        let band = Service::Ign.asphaltness();
        let high = 2.0 + IGN_TUNING.brighter_by;
        for asphalt in [[81, 91, 101], [88, 101, 110], [75, 83, 96], [102, 111, 116], [98, 106, 109], [73, 89, 102], [84, 103, 107], [44, 51, 57]] {
            assert!(f64::from(band(asphalt)) <= 1.0, "asphalt {asphalt:?}: {}", band(asphalt));
        }
        for border in [[156, 164, 175], [152, 157, 153], [184, 197, 203], [180, 144, 146], [206, 146, 141], [125, 122, 113], [137, 135, 122], [188, 187, 182], [86, 151, 145], [107, 185, 223]] {
            assert!(f64::from(band(border)) >= high, "border {border:?}: {}", band(border));
        }
        assert!(asphaltness([156, 164, 175]) < 1.0 && asphaltness([86, 151, 145]) < 1.0, "PDOK's band misses them");
        assert_eq!(Service::Pdok.asphaltness()([125, 122, 113]), asphaltness([125, 122, 113]));
    }

    /// IGN's photo: asked for at its own 0.2 m on UTM 31N, in tiles of
    /// 500 m (2500 pixels), placed as it comes (no averaging).
    #[test]
    fn ign_tiles_requests_and_placing() {
        let ign = Service::Ign;
        let g = [511_900.0, 5_188_900.0, 512_960.0, 5_190_100.0];
        let t = ign.tiles(g);
        assert_eq!(t.len(), 3 * 3);
        assert_eq!(t[0], [511_900.0, 5_189_900.0, 512_400.0, 5_190_100.0]);
        assert!(t.iter().all(|t| ign.px(*t).0 <= MAX_PX && ign.px(*t).1 <= MAX_PX));
        assert_eq!(
            ign.url(t[0]),
            "https://data.geopf.fr/wms-r?service=WMS&request=GetMap&version=1.3.0&layers=ORTHOIMAGERY.ORTHOPHOTOS&styles=&crs=EPSG:32631&bbox=511900.0,5189900.0,512400.0,5190100.0&width=2500&height=1000&format=image/jpeg"
        );
        // ~1.3 km^2 at ~4 bytes a square metre.
        assert!((4_000_000..6_000_000).contains(&ign.estimate(g)), "{}", ign.estimate(g));
        // The PDOK fixture (40 x 60) as if it were an IGN tile of 8 x 12 m.
        let bytes = include_bytes!("../testdata/pdok_2024_40x60.jpg");
        let img = jpeg::decode(bytes).unwrap();
        let mut p = blank([0.0, 0.0, 10.0, 12.0], Grid::Utm(31));
        assert_eq!(p.epsg, Some(25831));
        ign.place(&mut p, [2.0, 0.0, 10.0, 12.0], bytes).unwrap();
        for (c, r) in [(0, 0), (7, 13), (39, 59)] {
            assert_eq!(&p.rgb[3 * (r * p.cols + 10 + c)..3 * (r * p.cols + 10 + c) + 3], &img.rgb[3 * (r * 40 + c)..3 * (r * 40 + c) + 3]);
        }
    }
}
