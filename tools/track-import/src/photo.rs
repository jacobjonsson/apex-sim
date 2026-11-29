use crate::build::EdgeTuning;
use crate::geotiff::Photo;
use crate::grid::Grid;
use crate::jpeg;
use crate::terrain;
use std::path::Path;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Service {
    Pdok,
    Ign,
    Rlp,
}

pub const WMS: &str = "https://service.pdok.nl/hwh/luchtfotorgb/wms/v1_0";
pub const LAYER: &str = "2024_orthoHR";
pub const YEAR: &str = "2024";
pub const IGN_WMS: &str = "https://data.geopf.fr/wms-r";
pub const IGN_LAYER: &str = "ORTHOIMAGERY.ORTHOPHOTOS";
pub const RLP_WMS: &str = "https://geo4.service24.rlp.de/wms/rp_dop20.fcgi";
pub const RLP_LAYER: &str = "rp_dop20";
pub const MAX_PX: usize = 2500;
pub const CELL: f64 = 0.2;
pub const MARGIN: f64 = 60.0;
const ROUND: f64 = 10.0;

impl Service {
    pub fn of(src: terrain::Source) -> Self {
        src.photo().unwrap_or(Self::Pdok)
    }

    fn wms(self) -> (&'static str, &'static str, u32) {
        match self {
            Self::Pdok => (WMS, LAYER, 28992),
            Self::Ign => (IGN_WMS, IGN_LAYER, 32631),
            Self::Rlp => (RLP_WMS, RLP_LAYER, 25832),
        }
    }

    pub fn crs(self) -> u32 {
        self.wms().2
    }

    pub fn fetch_cell(self) -> f64 {
        match self {
            Self::Pdok => 0.1,
            Self::Ign | Self::Rlp => 0.2,
        }
    }

    fn down(self) -> usize {
        (CELL / self.fetch_cell()).round() as usize
    }

    pub fn tile(self) -> f64 {
        MAX_PX as f64 * self.fetch_cell()
    }

    fn bytes_per_m2(self) -> f64 {
        match self {
            Self::Pdok => 12.5,
            Self::Ign => 4.0,
            Self::Rlp => 5.0,
        }
    }

    pub fn file_name(self) -> String {
        format!("photo_{}.tif", self.wms().1)
    }

    pub fn url(self, [e0, n0, e1, n1]: [f64; 4]) -> String {
        let (wms, layer, crs) = self.wms();
        let (w, h) = self.px([e0, n0, e1, n1]);
        format!("{wms}?service=WMS&request=GetMap&version=1.3.0&layers={layer}&styles=&crs=EPSG:{crs}&bbox={e0:.1},{n0:.1},{e1:.1},{n1:.1}&width={w}&height={h}&format=image/jpeg")
    }

    fn px(self, g: [f64; 4]) -> (usize, usize) {
        let cell = self.fetch_cell();
        (((g[2] - g[0]) / cell).round() as usize, ((g[3] - g[1]) / cell).round() as usize)
    }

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

    pub fn estimate(self, g: [f64; 4]) -> u64 {
        ((g[2] - g[0]) * (g[3] - g[1]) * self.bytes_per_m2()) as u64
    }

    pub fn what(self) -> &'static str {
        match self {
            Self::Pdok => "aerial photo (PDOK Luchtfoto 8 cm RGB, JPEG tiles assembled into an RGB GeoTIFF)",
            Self::Ign => "aerial photo (IGN BD ORTHO 20 cm RGB, JPEG tiles assembled into an RGB GeoTIFF)",
            Self::Rlp => "aerial photo (LVermGeo RLP DOP20 20 cm RGB, JPEG tiles assembled into an RGB GeoTIFF)",
        }
    }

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

    pub fn tuning(self) -> EdgeTuning {
        match self {
            Self::Pdok => TUNING,
            Self::Ign => IGN_TUNING,
            Self::Rlp => RLP_TUNING,
        }
    }

    pub fn licence(self) -> &'static str {
        match self {
            Self::Pdok => LICENCE,
            Self::Ign => "Licence Ouverte / Open Licence 2.0 (Etalab; IGN)",
            Self::Rlp => crate::rlp::LICENCE,
        }
    }

    pub fn licence_line(self) -> &'static str {
        match self {
            Self::Pdok => "aerial photo (c) Beeldmateriaal Nederland via PDOK, CC BY 4.0",
            Self::Ign => "aerial photo IGN BD ORTHO via the Geoplateforme under the Licence Ouverte Etalab 2.0 (credit: IGN)",
            Self::Rlp => "aerial photo LVermGeo RLP DOP20 under the Datenlizenz Deutschland Namensnennung 2.0 (credit: GeoBasis-DE / LVermGeoRP)",
        }
    }

    pub fn credits(self, years: &[u32]) -> String {
        match self {
            Self::Pdok => format!(" Asphalt edges: aerial photo Luchtfoto {YEAR} Ortho 8 cm RGB (c) Beeldmateriaal Nederland, via PDOK, CC BY 4.0."),
            Self::Ign => format!(" Asphalt edges: aerial photo IGN BD ORTHO{}, 20 cm RGB, via the Geoplateforme, Licence Ouverte Etalab 2.0.", flown(years)),
            Self::Rlp => format!(" Asphalt edges: aerial photo DOP20 (2023), 20 cm RGB, {}.", crate::rlp::ATTRIBUTION),
        }
    }
}

fn flown(years: &[u32]) -> String {
    match years {
        [] => String::new(),
        [y] => format!(" {y}"),
        [rest @ .., last] => format!(" {} and {last}", rest.iter().map(u32::to_string).collect::<Vec<_>>().join(", ")),
    }
}

pub fn file_name_for(src: terrain::Source) -> String {
    Service::of(src).file_name()
}

pub fn file_name() -> String {
    Service::Pdok.file_name()
}

pub fn tuning(src: terrain::Source) -> EdgeTuning {
    Service::of(src).tuning()
}

pub fn box_around(points: &[(f64, f64)]) -> Option<[f64; 4]> {
    if points.is_empty() {
        return None;
    }
    let lo = |f: fn(&(f64, f64)) -> f64| ((points.iter().map(f).fold(f64::INFINITY, f64::min) - MARGIN) / ROUND).floor() * ROUND;
    let hi = |f: fn(&(f64, f64)) -> f64| ((points.iter().map(f).fold(f64::NEG_INFINITY, f64::max) + MARGIN) / ROUND).ceil() * ROUND;
    Some([lo(|p| p.0), lo(|p| p.1), hi(|p| p.0), hi(|p| p.1)])
}

pub fn blank(g: [f64; 4], grid: Grid) -> Photo {
    let (cols, rows) = (((g[2] - g[0]) / CELL).round() as usize, ((g[3] - g[1]) / CELL).round() as usize);
    Photo::blank(cols, rows, (g[0], g[3]), CELL, Some(grid.epsg()))
}

pub fn asphaltness([r, g, b]: [u8; 3]) -> f32 {
    let (r, g, b) = (f32::from(r), f32::from(g), f32::from(b));
    let y = 0.299 * r + 0.587 * g + 0.114 * b;
    let warm = (0.5 * (r + g) - b) / y.max(WARM_FLOOR) * WARM_SCALE;
    warm.max(0.0) + BRIGHT_SCALE * (y - BRIGHT_FROM).max(0.0)
}

const WARM_FLOOR: f32 = 50.0;
const WARM_SCALE: f32 = 100.0;
const BRIGHT_FROM: f32 = 200.0;
const BRIGHT_SCALE: f32 = 1.0;

pub const TUNING: EdgeTuning = EdgeTuning { asphalt_max: 12.0, brighter_factor: 1.0, brighter_by: 6.0 };

pub const IGN_TUNING: EdgeTuning = TUNING;

pub const RLP_TUNING: EdgeTuning = EdgeTuning { asphalt_max: 12.0, brighter_factor: 1.0, brighter_by: 6.0 };


pub fn asphaltness_ign([r, g, b]: [u8; 3]) -> f32 {
    let warm_bright = asphaltness([r, g, b]);
    let (rf, gf, bf) = (f32::from(r), f32::from(g), f32::from(b));
    let y = 0.299 * rf + 0.587 * gf + 0.114 * bf;
    let chroma = f32::from(r.max(g).max(b) - r.min(g).min(b));
    warm_bright + IGN_BRIGHT_SCALE * (y - IGN_BRIGHT_FROM).max(0.0) + IGN_CHROMA_SCALE * (chroma - IGN_CHROMA_FROM).max(0.0)
}

const IGN_BRIGHT_FROM: f32 = 112.0;
const IGN_BRIGHT_SCALE: f32 = 0.5;
const IGN_CHROMA_FROM: f32 = 32.0;
const IGN_CHROMA_SCALE: f32 = 0.5;

impl Service {
    pub fn kerb_levels(self) -> crate::kerbs::Levels {
        match self {
            Self::Pdok => crate::kerbs::PDOK_LEVELS,
            Self::Ign => crate::kerbs::IGN_LEVELS,
            Self::Rlp => crate::kerbs::RLP_LEVELS,
        }
    }

    pub fn asphaltness(self) -> fn([u8; 3]) -> f32 {
        match self {
            Self::Pdok | Self::Rlp => asphaltness,
            Self::Ign => asphaltness_ign,
        }
    }
}

pub const BAND_WHITE: f64 = 50.0;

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

pub const LICENCE: &str = "Creative Commons Attribution 4.0 (Beeldmateriaal Nederland)";

#[cfg(test)]
mod tests {
    use super::*;
    use crate::build::{EdgeSource, intensity_edge};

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
        assert!((10_000_000..20_000_000).contains(&pdok.estimate(g)), "{}", pdok.estimate(g));
        let p = blank(g, Grid::Rd);
        assert_eq!((p.cols, p.rows, p.origin, p.pixel, p.epsg), (5550, 4800, (97_170.0, 489_730.0), CELL, Some(28992)));
    }

    #[test]
    fn places_a_tile_averaged_down() {
        let bytes = include_bytes!("../testdata/pdok_2024_40x60.jpg");
        let img = jpeg::decode(bytes).unwrap();
        let tile = [97_627.0, 489_294.0, 97_631.0, 489_300.0];
        let mut p = blank([97_625.0, 489_290.0, 97_635.0, 489_300.0], Grid::Rd);
        Service::Pdok.place(&mut p, tile, bytes).unwrap();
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

    #[test]
    fn asphalt_reads_low_and_its_borders_high() {
        let low = TUNING.asphalt_max;
        let high = 2.0 + TUNING.brighter_by;
        for asphalt in [[160, 164, 163], [150, 155, 151], [145, 149, 148], [78, 92, 108], [126, 133, 138], [171, 172, 174]] {
            assert!(f64::from(asphaltness(asphalt)) <= low.min(4.0), "asphalt {asphalt:?}: {}", asphaltness(asphalt));
        }
        for border in [[121, 139, 115], [146, 147, 134], [172, 163, 152], [220, 210, 190], [250, 250, 248], [149, 84, 72], [254, 235, 216]] {
            assert!(f64::from(asphaltness(border)) >= high, "border {border:?}: {}", asphaltness(border));
        }
        let img = jpeg::decode(include_bytes!("../testdata/pdok_2024_40x60.jpg")).unwrap();
        let band = |row: usize| asphaltness(img.rgb[3 * (row * 40 + 20)..3 * (row * 40 + 20) + 3].try_into().unwrap());
        assert!((8..25).all(|r| f64::from(band(r)) > TUNING.brighter_by), "{:?}", (8..25).map(band).collect::<Vec<_>>());
        assert!((26..30).all(|r| band(r) > 20.0), "{:?}", (26..30).map(band).collect::<Vec<_>>());
        assert!((32..42).all(|r| f64::from(band(r)) < TUNING.brighter_by), "{:?}", (32..42).map(band).collect::<Vec<_>>());
        assert!((42..60).all(|r| band(r) < 3.0), "{:?}", (42..60).map(band).collect::<Vec<_>>());
    }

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
    fn rlp_asphalt_reads_low_and_its_borders_high() {
        let band = Service::Rlp.asphaltness();
        let t = Service::Rlp.tuning();
        for asphalt in [[119, 122, 129], [124, 125, 130], [129, 129, 131], [116, 115, 123], [152, 153, 155], [150, 149, 154], [145, 146, 150]] {
            assert!(f64::from(band(asphalt)) <= 1.0, "asphalt {asphalt:?}: {}", band(asphalt));
        }
        for border in [[114, 116, 105], [123, 125, 112], [110, 118, 97], [103, 112, 93], [148, 146, 133], [164, 160, 148], [221, 221, 221], [225, 223, 224]] {
            assert!(f64::from(band(border)) >= t.brighter_by + 2.0, "border {border:?}: {}", band(border));
        }
    }

    #[test]
    fn credits_name_the_year_and_licence() {
        let pdok = Service::Pdok.credits(&[]);
        assert!(pdok.contains("Luchtfoto 2024") && pdok.contains("CC BY 4.0"));
        assert_eq!((file_name(), file_name_for(terrain::Source::Ahn4)), ("photo_2024_orthoHR.tif".to_string(), "photo_2024_orthoHR.tif".to_string()));
        let ign = Service::Ign.credits(&[2023, 2026]);
        assert!(ign.contains("IGN BD ORTHO 2023 and 2026, 20 cm") && ign.contains("Etalab 2.0"), "{ign}");
        assert!(Service::Ign.credits(&[2023]).contains("BD ORTHO 2023, 20 cm") && Service::Ign.credits(&[]).contains("BD ORTHO, 20 cm"));
        assert_eq!(file_name_for(terrain::Source::IgnLidarHd), "photo_ORTHOIMAGERY.ORTHOPHOTOS.tif");
        assert_eq!((Service::of(terrain::Source::Ahn4), Service::of(terrain::Source::IgnLidarHd)), (Service::Pdok, Service::Ign));
    }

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
        assert!((4_000_000..6_000_000).contains(&ign.estimate(g)), "{}", ign.estimate(g));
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
