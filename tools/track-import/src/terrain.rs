use crate::grid::Grid;
use serde::Deserialize;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Source {
    #[default]
    EnvironmentAgency,
    LombardiaDtm5,
    WalloniaMnt,
    Ahn4,
    IgnLidarHd,
    RlpDgm1,
    CopernicusGlo30 { zone: u8, local: Option<&'static Source>, clock: &'static str },
}

pub const NAMES: &[&str] = &["environment_agency", "lombardia_dtm5", "wallonia_mnt", "ahn4", "ign_lidar_hd", "rlp_dgm1", "copernicus_glo30"];
const BY_NAME: [Source; 7] = [
    Source::EnvironmentAgency,
    Source::LombardiaDtm5,
    Source::WalloniaMnt,
    Source::Ahn4,
    Source::IgnLidarHd,
    Source::RlpDgm1,
    Source::CopernicusGlo30 { zone: 0, local: None, clock: "UTC" },
];

static NATIONAL: [Source; 6] = [Source::IgnLidarHd, Source::RlpDgm1, Source::Ahn4, Source::WalloniaMnt, Source::LombardiaDtm5, Source::EnvironmentAgency];

impl<'de> Deserialize<'de> for Source {
    fn deserialize<D: serde::Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let name = String::deserialize(d)?;
        Source::from_name(&name).ok_or_else(|| serde::de::Error::unknown_variant(&name, NAMES))
    }
}

fn holds(r: [f64; 4], [s, w, n, e]: [f64; 4]) -> bool {
    (r[0]..=r[2]).contains(&s) && (r[0]..=r[2]).contains(&n) && (r[1]..=r[3]).contains(&w) && (r[1]..=r[3]).contains(&e)
}

pub fn utm_zone(lon: f64) -> u8 {
    (((lon + 180.0) / 6.0).floor() as i32).clamp(0, 59) as u8 + 1
}

pub const IGN_WMS: &str = "https://data.geopf.fr/wms-r";
pub const IGN_DTM: &str = "IGNF_LIDAR-HD_MNT_ELEVATION.ELEVATIONGRIDCOVERAGE.LAMB93";
pub const IGN_DSM: &str = "IGNF_LIDAR-HD_MNS_ELEVATION.ELEVATIONGRIDCOVERAGE.LAMB93";
pub const IGN_CELL: f64 = 0.5;
pub const IGN_TILE: f64 = 1000.0;
const IGN_BYTES_PER_M2: f64 = 4.0 / (IGN_CELL * IGN_CELL);

pub fn ign_url(layer: &str, [e0, n0, e1, n1]: [f64; 4]) -> String {
    let (w, h) = (((e1 - e0) / IGN_CELL).round(), ((n1 - n0) / IGN_CELL).round());
    format!("{IGN_WMS}?SERVICE=WMS&VERSION=1.3.0&REQUEST=GetMap&LAYERS={layer}&STYLES=&CRS=EPSG:32631&BBOX={e0:.0},{n0:.0},{e1:.0},{n1:.0}&WIDTH={w:.0}&HEIGHT={h:.0}&FORMAT=image/geotiff")
}

fn tiles_of([e0, n0, e1, n1]: [f64; 4], side: f64) -> Vec<[f64; 4]> {
    let cuts = |a: f64, b: f64| {
        let n = ((b - a) / side).ceil().max(1.0) as usize;
        (0..n).map(move |k| (a + k as f64 * side, (a + (k + 1) as f64 * side).min(b)))
    };
    let mut tiles = Vec::new();
    for (s, n) in cuts(n0, n1).collect::<Vec<_>>().into_iter().rev() {
        for (w, e) in cuts(e0, e1) {
            tiles.push([w, s, e, n]);
        }
    }
    tiles
}

pub const ALL: &[Source] = &BY_NAME;

pub const LOMBARDIA_DTM5: &str = "https://www.cartografia.servizirl.it/arcgis2/rest/services/BaseMap/DTM5_RL_img/ImageServer";
pub const LOMBARDIA_CELL: f64 = 5.0;

pub fn lombardia_url([e0, n0, e1, n1]: [f64; 4]) -> String {
    let (w, h) = (((e1 - e0) / LOMBARDIA_CELL).round(), ((n1 - n0) / LOMBARDIA_CELL).round());
    format!(
        "{LOMBARDIA_DTM5}/exportImage?bbox={e0:.0},{n0:.0},{e1:.0},{n1:.0}&bboxSR=32632&imageSR=32632&size={w:.0},{h:.0}&format=tiff&pixelType=F32&noData=-9999&compression=LZW&interpolation=RSP_NearestNeighbor&f=image"
    )
}

pub const AHN_WCS: &str = "https://service.pdok.nl/rws/ahn/wcs/v1_0";
pub const AHN_CELL: f64 = 0.5;
pub const AHN_TILE: f64 = 2000.0;
const AHN_BYTES_PER_M2: f64 = 10.5;

pub fn ahn_url(coverage: &str, [e0, n0, e1, n1]: [f64; 4]) -> String {
    format!("{AHN_WCS}?service=WCS&request=GetCoverage&version=2.0.1&coverageId={coverage}&format=image/tiff&subset=x({e0:.0},{e1:.0})&subset=y({n0:.0},{n1:.0})")
}

pub fn ahn_tiles(g: [f64; 4]) -> Vec<[f64; 4]> {
    tiles_of(g, AHN_TILE)
}

#[derive(Debug, Clone)]
pub struct Coverage {
    pub what: &'static str,
    pub url: String,
    pub estimate: u64,
}

impl Source {
    pub fn from_name(name: &str) -> Option<Self> {
        NAMES.iter().position(|n| *n == name).map(|k| BY_NAME[k])
    }

    pub fn name(self) -> &'static str {
        let k = BY_NAME.iter().position(|s| std::mem::discriminant(s) == std::mem::discriminant(&self)).unwrap_or(0);
        NAMES[k]
    }

    pub fn located(self, bbox: [f64; 4]) -> Self {
        match self {
            Self::CopernicusGlo30 { .. } => {
                let (lat, lon) = (0.5 * (bbox[0] + bbox[2]), 0.5 * (bbox[1] + bbox[3]));
                Self::CopernicusGlo30 { zone: utm_zone(lon), local: NATIONAL.iter().find(|s| holds(s.region().0, bbox)), clock: crate::zones::at(lat, lon) }
            }
            s => s,
        }
    }

    pub fn far_source(self) -> Self {
        match self {
            Self::EnvironmentAgency | Self::Ahn4 | Self::CopernicusGlo30 { .. } => self,
            s => {
                let Grid::Utm(zone) = s.grid() else { unreachable!("{s:?}: only the Environment Agency's and AHN4 are off UTM") };
                Self::CopernicusGlo30 { zone, local: NATIONAL.iter().find(|n| **n == s), clock: s.time_zone() }
            }
        }
    }

    pub fn far_surface_only(self) -> bool {
        self.far_source().by_ranges()
    }

    pub fn grid(self) -> Grid {
        match self {
            Self::EnvironmentAgency => Grid::Osgb,
            Self::LombardiaDtm5 => Grid::Utm(32),
            Self::WalloniaMnt => Grid::Utm(31),
            Self::Ahn4 => Grid::Rd,
            Self::IgnLidarHd => Grid::Utm(31),
            Self::RlpDgm1 => Grid::Utm(32),
            Self::CopernicusGlo30 { zone, .. } => Grid::Utm(zone),
        }
    }

    pub fn region(self) -> ([f64; 4], &'static str) {
        match self {
            Self::EnvironmentAgency => ([49.0, -9.0, 61.0, 2.5], "Great Britain"),
            Self::LombardiaDtm5 => ([44.6, 8.4, 46.7, 11.5], "Lombardy"),
            Self::WalloniaMnt => ([49.45, 2.8, 50.85, 6.45], "Wallonia"),
            Self::Ahn4 => ([50.7, 3.3, 53.6, 7.25], "the Netherlands"),
            Self::IgnLidarHd => ([42.3, 0.0, 51.1, 6.0], "metropolitan France in UTM zone 31 (0 to 6 E)"),
            Self::RlpDgm1 => ([48.95, 6.1, 50.95, 8.52], "Rhineland-Palatinate"),
            Self::CopernicusGlo30 { .. } => ([-80.0, -180.0, 84.0, 180.0], "the world between 80 S and 84 N"),
        }
    }

    pub fn align(self, g: [f64; 4]) -> [f64; 4] {
        match self {
            Self::RlpDgm1 => crate::rlp::align(g),
            _ => g,
        }
    }

    pub fn dtm(self, g: [f64; 4]) -> Coverage {
        let cells = (g[2] - g[0]) * (g[3] - g[1]);
        match self {
            Self::RlpDgm1 => Coverage {
                what: "terrain (LVermGeo RLP DGM1 1 m, 1 km GeoTIFF tiles found by name and assembled, gaps filled)",
                url: crate::rlp::listing_url(crate::rlp::DGM1, g[0], g[1]),
                estimate: (cells * crate::rlp::DGM1_BYTES_PER_M2) as u64,
            },
            Self::CopernicusGlo30 { zone, .. } => Coverage {
                what: "terrain (Copernicus DEM GLO-30, a surface model, 1 arc-second: the 1024 px blocks round the box, read by HTTP Range, resampled to 10 m)",
                url: crate::copernicus::first_url(Grid::Utm(zone), g),
                estimate: crate::copernicus::estimate(Grid::Utm(zone), g),
            },
            Self::EnvironmentAgency => {
                Coverage { what: "terrain (EA LIDAR DTM 1 m, GeoTIFF)", url: crate::fetch::dtm_url(g), estimate: (cells * 5.0) as u64 }
            }
            Self::LombardiaDtm5 => Coverage {
                what: "terrain (Regione Lombardia DTM 5 m, LZW GeoTIFF)",
                url: lombardia_url(g),
                estimate: (cells / (LOMBARDIA_CELL * LOMBARDIA_CELL) * 4.5) as u64,
            },
            Self::WalloniaMnt => Coverage {
                what: "terrain (SPW MNT 2013-2014 1 m, rows of heights every 2 m from the Profil service, written as a GeoTIFF)",
                url: crate::profile::PROFIL.into(),
                estimate: (cells / (crate::profile::CELL * crate::profile::CELL) * crate::profile::ANSWER_BYTES) as u64,
            },
            Self::Ahn4 => Coverage { what: "terrain (AHN4 DTM 0.5 m, tiles assembled into a GeoTIFF, gaps filled)", url: ahn_url(AHN_DTM, g), estimate: (cells * AHN_BYTES_PER_M2) as u64 },
            Self::IgnLidarHd => Coverage {
                what: "terrain (IGN LiDAR HD MNT 0.5 m, WMS-R GeoTIFF tiles assembled into a GeoTIFF, gaps filled)",
                url: ign_url(IGN_DTM, g),
                estimate: (cells * IGN_BYTES_PER_M2) as u64,
            },
        }
    }

    pub fn dsm(self, g: [f64; 4]) -> Option<Coverage> {
        let cells = (g[2] - g[0]) * (g[3] - g[1]);
        match self {
            Self::EnvironmentAgency => Some(Coverage {
                what: "surface (EA LIDAR first return DSM 1 m, GeoTIFF)",
                url: crate::fetch::dsm_url(g),
                estimate: (cells * 5.0) as u64,
            }),
            Self::Ahn4 => Some(Coverage { what: "surface (AHN4 DSM 0.5 m, tiles assembled into a GeoTIFF)", url: ahn_url(AHN_DSM, g), estimate: (cells * AHN_BYTES_PER_M2) as u64 }),
            Self::IgnLidarHd => Some(Coverage {
                what: "surface (IGN LiDAR HD MNS 0.5 m, WMS-R GeoTIFF tiles assembled into a GeoTIFF)",
                url: ign_url(IGN_DSM, g),
                estimate: (cells * IGN_BYTES_PER_M2) as u64,
            }),
            Self::RlpDgm1 => Some(Coverage {
                what: "surface (LVermGeo RLP DOM1 1 m, 1 km GeoTIFF tiles found by name and assembled)",
                url: crate::rlp::listing_url(crate::rlp::DOM1, g[0], g[1]),
                estimate: (cells * crate::rlp::DOM1_BYTES_PER_M2) as u64,
            }),
            Self::LombardiaDtm5 | Self::WalloniaMnt | Self::CopernicusGlo30 { .. } => None,
        }
    }

    pub fn tiled(self) -> bool {
        matches!(self, Self::Ahn4 | Self::IgnLidarHd | Self::RlpDgm1)
    }

    pub fn by_ranges(self) -> bool {
        matches!(self, Self::CopernicusGlo30 { .. })
    }

    pub fn tile_coverage(self, surface: bool) -> &'static str {
        match (self, surface) {
            (Self::IgnLidarHd, false) => IGN_DTM,
            (Self::IgnLidarHd, true) => IGN_DSM,
            (Self::RlpDgm1, false) => crate::rlp::DGM1,
            (Self::RlpDgm1, true) => crate::rlp::DOM1,
            (_, false) => AHN_DTM,
            (_, true) => AHN_DSM,
        }
    }

    pub fn tile_cell(self) -> f64 {
        match self {
            Self::IgnLidarHd => IGN_CELL,
            Self::RlpDgm1 => crate::rlp::CELL,
            _ => AHN_CELL,
        }
    }

    pub fn tile_side(self) -> f64 {
        match self {
            Self::IgnLidarHd => IGN_TILE,
            Self::RlpDgm1 => crate::rlp::TILE,
            _ => AHN_TILE,
        }
    }

    pub fn tiles(self, g: [f64; 4]) -> Vec<[f64; 4]> {
        tiles_of(g, self.tile_side())
    }

    pub fn tile_url(self, coverage: &str, t: [f64; 4]) -> String {
        match self {
            Self::IgnLidarHd => ign_url(coverage, t),
            Self::RlpDgm1 => crate::rlp::listing_url(coverage, t[0], t[1]),
            _ => ahn_url(coverage, t),
        }
    }

    pub fn by_profiles(self) -> bool {
        self == Self::WalloniaMnt
    }

    pub fn datum(self) -> &'static str {
        match self {
            Self::EnvironmentAgency => "Ordnance Datum",
            Self::LombardiaDtm5 => "mean sea level",
            Self::WalloniaMnt => "the Ostend datum (DNG/TAW)",
            Self::Ahn4 => "NAP",
            Self::IgnLidarHd => "NGF-IGN69",
            Self::RlpDgm1 => "DHHN2016",
            Self::CopernicusGlo30 { .. } => "the EGM2008 geoid",
        }
    }

    pub fn licence_line(self) -> &'static str {
        match self {
            Self::EnvironmentAgency => "Environment Agency LiDAR under the Open Government Licence v3.0",
            Self::LombardiaDtm5 => "Regione Lombardia DTM 5 m under CC BY 4.0 (credit: Regione Lombardia)",
            Self::WalloniaMnt => "SPW Relief de la Wallonie MNT 2013-2014 under CC BY 4.0 (credit: Service public de Wallonie)",
            Self::Ahn4 => "AHN4 (Actueel Hoogtebestand Nederland) via PDOK under CC0 1.0",
            Self::IgnLidarHd => "IGN LiDAR HD (MNT, MNS) via the Geoplateforme under the Licence Ouverte Etalab 2.0 (credit: IGN)",
            Self::RlpDgm1 => crate::rlp::LICENCE_LINE,
            Self::CopernicusGlo30 { .. } => crate::copernicus::LICENCE_LINE,
        }
    }

    pub fn scenery_credit(self) -> Option<[&'static str; 3]> {
        match self {
            Self::EnvironmentAgency => Some([
                "Trees and building heights: Environment Agency LIDAR Composite First Return DSM, 1 m, minus the DTM.",
                "  (c) Environment Agency copyright and/or database right 2022. All rights reserved.",
                "  Open Government Licence v3.0: https://www.nationalarchives.gov.uk/doc/open-government-licence/version/3/",
            ]),
            Self::Ahn4 => Some([
                "Trees and building heights: Actueel Hoogtebestand Nederland (AHN4, flown 2020-2022), 0.5 m DSM minus the DTM,",
                "  via PDOK (https://service.pdok.nl/rws/ahn/wcs/v1_0).",
                "  CC0 1.0: https://creativecommons.org/publicdomain/zero/1.0/",
            ]),
            Self::IgnLidarHd => Some([
                "Trees and building heights: IGN, LiDAR HD, 0.5 m MNS (surface) minus the MNT (ground),",
                "  via the Geoplateforme (https://data.geopf.fr/wms-r).",
                "  Licence Ouverte / Open Licence 2.0 (Etalab): https://www.etalab.gouv.fr/licence-ouverte-open-licence/",
            ]),
            Self::RlpDgm1 => Some(crate::rlp::SCENERY_CREDIT),
            Self::LombardiaDtm5 | Self::WalloniaMnt | Self::CopernicusGlo30 { .. } => None,
        }
    }

    pub fn credits(self) -> String {
        match self {
            Self::EnvironmentAgency => format!(
                "Terrain: Environment Agency LIDAR Composite DTM {EA_DTM_YEAR}, 1 m (c) Environment Agency copyright and/or database right {EA_DTM_YEAR}."
            ),
            Self::LombardiaDtm5 => "Terrain: Regione Lombardia DTM 5x5 (2015 edition), 5 m (c) Regione Lombardia, CC BY 4.0.".into(),
            Self::WalloniaMnt => "Terrain: Service public de Wallonie (SPW), Relief de la Wallonie - Modele Numerique de Terrain (MNT) 2013-2014, 1 m, sampled every 2 m, CC BY 4.0.".into(),
            Self::Ahn4 => "Terrain and surface: Actueel Hoogtebestand Nederland (AHN4, flown 2020-2022), 0.5 m DTM and DSM, via PDOK, CC0 1.0.".into(),
            Self::IgnLidarHd => "Terrain and surface: IGN, LiDAR HD, 0.5 m MNT and MNS, via the Geoplateforme, Licence Ouverte Etalab 2.0.".into(),
            Self::RlpDgm1 => crate::rlp::CREDITS.into(),
            Self::CopernicusGlo30 { .. } => crate::copernicus::CREDITS.into(),
        }
    }

    pub fn licence(self) -> &'static str {
        match self {
            Self::EnvironmentAgency => "Open Government Licence v3.0",
            Self::LombardiaDtm5 => "Creative Commons Attribution 4.0 (Regione Lombardia)",
            Self::WalloniaMnt => "Creative Commons Attribution 4.0 (Service public de Wallonie)",
            Self::Ahn4 => "CC0 1.0 (Actueel Hoogtebestand Nederland)",
            Self::IgnLidarHd => "Licence Ouverte / Open Licence 2.0 (Etalab; IGN)",
            Self::RlpDgm1 => crate::rlp::LICENCE,
            Self::CopernicusGlo30 { .. } => crate::copernicus::LICENCE,
        }
    }

    pub fn time_zone(self) -> &'static str {
        match self {
            Self::EnvironmentAgency => "Europe/London",
            Self::LombardiaDtm5 => "Europe/Rome",
            Self::WalloniaMnt => "Europe/Brussels",
            Self::Ahn4 => "Europe/Amsterdam",
            Self::IgnLidarHd => "Europe/Paris",
            Self::RlpDgm1 => "Europe/Berlin",
            Self::CopernicusGlo30 { local, clock, .. } => local.map_or(clock, |s| s.time_zone()),
        }
    }

    pub fn has_intensity(self) -> bool {
        self == Self::EnvironmentAgency
    }

    pub fn has_far(self) -> bool {
        matches!(self.far_source(), Self::EnvironmentAgency | Self::Ahn4 | Self::CopernicusGlo30 { .. })
    }

    pub fn far_coverage(self, g: [f64; 4], cell: f64, surface: bool) -> Option<Coverage> {
        let (w, h) = crate::fetch::far_size(g, cell);
        match self.far_source() {
            Self::CopernicusGlo30 { zone, .. } if !surface => Some(Coverage {
                what: "far ground and surface (Copernicus DEM GLO-30, a surface model, 1 arc-second: the 1024 px blocks round the box, read by HTTP Range, resampled to 10 m)",
                url: crate::copernicus::first_url(Grid::Utm(zone), g),
                estimate: crate::copernicus::estimate(Grid::Utm(zone), g),
            }),
            Self::EnvironmentAgency => Some(if surface {
                Coverage { what: "far surface (EA LIDAR first return DSM, scaled down, GeoTIFF)", url: crate::fetch::scaled_url(crate::fetch::DSM_WCS, crate::fetch::DSM_COVERAGE, g, cell), estimate: w * h * 13 / 2 }
            } else {
                Coverage { what: "far terrain (EA LIDAR DTM, scaled down, GeoTIFF)", url: crate::fetch::scaled_url(crate::fetch::WCS, crate::fetch::COVERAGE, g, cell), estimate: w * h * 13 / 2 }
            }),
            Self::Ahn4 => {
                let (what, coverage) = if surface { ("far surface (AHN4 DSM, scaled down to the far cell, GeoTIFF)", AHN_DSM) } else { ("far terrain (AHN4 DTM, scaled down to the far cell, GeoTIFF)", AHN_DTM) };
                Some(Coverage { what, url: format!("{}&SCALESIZE=x({w}),y({h})", ahn_url(coverage, g)), estimate: w * h * 3 })
            }
            _ => None,
        }
    }

    pub fn far_osm_density(self) -> (f64, f64) {
        match self {
            Self::Ahn4 => (200e3, 700e3),
            Self::EnvironmentAgency => (35e3, 80e3),
            _ => (60e3, 160e3),
        }
    }

    pub fn far_credit(self) -> Vec<String> {
        match self.far_source() {
            Self::CopernicusGlo30 { .. } => vec![
                format!("Ground and woods: Copernicus DEM GLO-30, 1 arc-second, resampled to 10 m, {},", crate::copernicus::ATTRIBUTION),
                "  from the AWS open-data bucket (https://copernicus-dem-30m.s3.amazonaws.com).".into(),
                "  A surface model (TanDEM-X radar, 2011-2015): one grid for the ground and the surface, so no tree is".into(),
                "  measured. The woods are OpenStreetMap's: under them the surface stands on the canopy, and the ground".into(),
                "  is taken that far below it (the depth below); the canopy is drawn in them alone, at that depth.".into(),
                "  No lone trees, hedge trees or roof heights (guessed from the footprints).".into(),
            ],
            Self::Ahn4 => vec![
                "Ground and canopy: Actueel Hoogtebestand Nederland (AHN4, flown 2020-2022), 0.5 m DTM and DSM scaled to 10 m,".into(),
                "  via PDOK (https://service.pdok.nl/rws/ahn/wcs/v1_0). CC0 1.0: https://creativecommons.org/publicdomain/zero/1.0/".into(),
                "  Water (the North Sea, lakes): where AHN4 has neither ground nor surface.".into(),
            ],
            _ => vec![
                "Ground and canopy: Environment Agency LIDAR Composite DTM 2022 and First Return DSM, scaled to 10 m.".into(),
                "  (c) Environment Agency copyright and/or database right 2022. All rights reserved.".into(),
                "  Open Government Licence v3.0: https://www.nationalarchives.gov.uk/doc/open-government-licence/version/3/".into(),
            ],
        }
    }

    pub fn photo(self) -> Option<crate::photo::Service> {
        match self {
            Self::Ahn4 => Some(crate::photo::Service::Pdok),
            Self::IgnLidarHd => Some(crate::photo::Service::Ign),
            Self::RlpDgm1 => Some(crate::photo::Service::Rlp),
            Self::CopernicusGlo30 { local, .. } => local.and_then(|s| s.photo()).filter(|p| self.grid().is_epsg(p.crs())),
            Self::EnvironmentAgency | Self::LombardiaDtm5 | Self::WalloniaMnt => None,
        }
    }

    pub fn has_photo(self) -> bool {
        self.photo().is_some()
    }
}

pub const AHN_DTM: &str = "dtm_05m";
pub const AHN_DSM: &str = "dsm_05m";

pub const EA_DTM_YEAR: &str = "2022";

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lombardia_export_over_a_box() {
        let src = Source::LombardiaDtm5;
        assert_eq!(src.grid(), Grid::Utm(32));
        let g = [520_600.0, 5_049_700.0, 523_900.0, 5_054_100.0];
        let c = src.dtm(g);
        assert_eq!(
            c.url,
            format!("{LOMBARDIA_DTM5}/exportImage?bbox=520600,5049700,523900,5054100&bboxSR=32632&imageSR=32632&size=660,880&format=tiff&pixelType=F32&noData=-9999&compression=LZW&interpolation=RSP_NearestNeighbor&f=image")
        );
        assert!((2_000_000..3_000_000).contains(&c.estimate), "{}", c.estimate);
        assert!(src.dsm(g).is_none() && !src.has_intensity() && src.has_far() && src.far_surface_only());
        assert_eq!(src.time_zone(), "Europe/Rome");
        assert!(crate::fetch::check_bbox(src, [45.604, 9.270, 45.636, 9.299]).is_ok());
        assert!(crate::fetch::check_bbox(src, [51.356, 0.255, 51.3615, 0.266]).is_err());
        #[derive(serde::Deserialize)]
        struct T {
            terrain: Source,
        }
        assert_eq!(toml::from_str::<T>("terrain = \"lombardia_dtm5\"").unwrap().terrain, src);
    }

    #[test]
    fn ahn4_over_a_box_in_tiles() {
        let src = Source::Ahn4;
        assert_eq!(src.grid(), Grid::Rd);
        assert!(src.tiled() && !src.by_profiles() && !Source::WalloniaMnt.tiled());
        let g = [96_300.0, 487_800.0, 99_100.0, 491_300.0];
        let c = src.dtm(g);
        assert_eq!(
            c.url,
            format!("{AHN_WCS}?service=WCS&request=GetCoverage&version=2.0.1&coverageId=dtm_05m&format=image/tiff&subset=x(96300,99100)&subset=y(487800,491300)")
        );
        assert!((90_000_000..120_000_000).contains(&c.estimate), "{}", c.estimate);
        assert!(src.dsm(g).unwrap().url.contains("coverageId=dsm_05m"));
        let tiles = ahn_tiles(g);
        assert_eq!(
            tiles,
            vec![
                [96_300.0, 489_800.0, 98_300.0, 491_300.0],
                [98_300.0, 489_800.0, 99_100.0, 491_300.0],
                [96_300.0, 487_800.0, 98_300.0, 489_800.0],
                [98_300.0, 487_800.0, 99_100.0, 489_800.0],
            ]
        );
        assert!(tiles.iter().all(|t| t[2] - t[0] <= AHN_TILE && t[3] - t[1] <= AHN_TILE));
        assert_eq!(ahn_tiles([0.0, 0.0, 2000.0, 100.0]).len(), 1);
        assert_eq!((src.datum(), src.time_zone()), ("NAP", "Europe/Amsterdam"));
        assert!(!src.has_intensity() && src.has_far());
        let far = src.far_coverage(g, 10.0, true).unwrap();
        assert!(far.url.contains("coverageId=dsm_05m") && far.url.ends_with("&SCALESIZE=x(280),y(350)"), "{}", far.url);
        assert!(!src.far_surface_only() && Source::LombardiaDtm5.far_coverage(g, 10.0, true).is_none());
        assert!(Source::LombardiaDtm5.far_coverage(g, 10.0, false).unwrap().url.starts_with(crate::copernicus::BUCKET));
        assert!(crate::fetch::check_bbox(src, [52.383, 4.535, 52.395, 4.552]).is_ok());
        assert!(crate::fetch::check_bbox(src, [50.4277, 5.9596, 50.4463, 5.9776]).is_err());
        #[derive(serde::Deserialize)]
        struct T {
            terrain: Source,
        }
        assert_eq!(toml::from_str::<T>("terrain = \"ahn4\"").unwrap().terrain, src);
    }

    #[test]
    fn ign_lidar_hd_over_a_box_in_tiles() {
        let src = Source::IgnLidarHd;
        assert_eq!(src.grid(), Grid::Utm(31));
        assert!(src.tiled() && !src.by_profiles() && src.has_far() && !src.has_intensity());
        assert_eq!(src.far_source(), Source::CopernicusGlo30 { zone: 31, local: Some(&Source::IgnLidarHd), clock: "Europe/Paris" });
        assert!(src.far_surface_only() && src.far_credit()[0].contains(crate::copernicus::ATTRIBUTION) && src.far_credit().iter().any(|l| l.contains("woods are OpenStreetMap's")));
        let g = [511_500.0, 5_188_600.0, 513_000.0, 5_190_400.0];
        let c = src.dtm(g);
        assert_eq!(
            c.url,
            format!("{IGN_WMS}?SERVICE=WMS&VERSION=1.3.0&REQUEST=GetMap&LAYERS={IGN_DTM}&STYLES=&CRS=EPSG:32631&BBOX=511500,5188600,513000,5190400&WIDTH=3000&HEIGHT=3600&FORMAT=image/geotiff")
        );
        assert_eq!(c.estimate, 43_200_000);
        assert!(src.dsm(g).unwrap().url.contains("LIDAR-HD_MNS"));
        let tiles = src.tiles(g);
        assert_eq!(tiles.len(), 2 * 2);
        assert_eq!(tiles[0], [511_500.0, 5_189_600.0, 512_500.0, 5_190_400.0]);
        assert!(tiles.iter().all(|t| (t[2] - t[0]) / IGN_CELL <= 5010.0 && (t[3] - t[1]) / IGN_CELL <= 5010.0));
        assert_eq!((src.tile_coverage(false), src.tile_coverage(true), src.tile_cell()), (IGN_DTM, IGN_DSM, 0.5));
        assert_eq!(src.tile_url(IGN_DSM, tiles[0]), ign_url(IGN_DSM, tiles[0]));
        assert_eq!((Source::Ahn4.tile_coverage(true), Source::Ahn4.tiles(g).len()), (AHN_DSM, 1));
        assert_eq!((src.datum(), src.time_zone()), ("NGF-IGN69", "Europe/Paris"));
        assert_eq!(src.photo(), Some(crate::photo::Service::Ign));
        assert!(src.scenery_credit().is_some() && src.credits().contains("Etalab 2.0"));
        assert!(crate::fetch::check_bbox(src, [46.8575, 3.1580, 46.8700, 3.1715]).is_ok());
        assert!(crate::fetch::check_bbox(src, [52.383, 4.535, 52.395, 4.552]).is_err());
        #[derive(serde::Deserialize)]
        struct T {
            terrain: Source,
        }
        assert_eq!(toml::from_str::<T>("terrain = \"ign_lidar_hd\"").unwrap().terrain, src);
    }

    #[test]
    fn rlp_tiles_by_name() {
        let src = Source::RlpDgm1;
        assert_eq!((src.grid(), src.tiled(), src.by_ranges(), src.tile_cell(), src.tile_side()), (Grid::Utm(32), true, false, 1.0, 1000.0));
        let g = src.align([352_400.0, 5_576_300.0, 354_100.0, 5_578_000.0]);
        assert_eq!(g, [352_000.0, 5_576_000.0, 355_000.0, 5_578_000.0]);
        assert_eq!(src.tiles(g).len(), 3 * 2);
        assert_eq!(src.tile_url(src.tile_coverage(true), src.tiles(g)[0]), "https://geobasis-rlp.de/data/dom1/current/tif/?P=dom1_32_352_5577_1_rp_*.tif");
        assert_eq!(Source::Ahn4.align(g), g);
        assert!(src.dsm(g).is_some() && src.scenery_credit().is_some() && src.credits().contains("dl-de/by-2-0"));
        assert_eq!((src.datum(), src.time_zone(), src.photo()), ("DHHN2016", "Europe/Berlin", Some(crate::photo::Service::Rlp)));
        assert!(crate::fetch::check_bbox(src, [50.3225, 6.9320, 50.3391, 6.9521]).is_ok());
        assert!(crate::fetch::check_bbox(src, [46.8577, 3.1580, 46.8698, 3.1712]).is_err());
    }

    #[test]
    fn copernicus_is_located_by_the_bbox() {
        #[derive(serde::Deserialize)]
        struct T {
            terrain: Source,
        }
        let named = toml::from_str::<T>("terrain = \"copernicus_glo30\"").unwrap().terrain;
        assert_eq!(named, Source::CopernicusGlo30 { zone: 0, local: None, clock: "UTC" });
        assert!(toml::from_str::<T>("terrain = \"glo30\"").is_err());
        for (k, name) in NAMES.iter().enumerate() {
            assert_eq!((Source::from_name(name), BY_NAME[k].name()), (Some(BY_NAME[k]), *name));
        }
        let mc = named.located([46.8577, 3.1580, 46.8698, 3.1712]);
        assert_eq!(mc, Source::CopernicusGlo30 { zone: 31, local: Some(&Source::IgnLidarHd), clock: "Europe/Paris" });
        assert_eq!((mc.grid(), mc.time_zone(), mc.photo(), mc.dsm([0.0; 4]).is_none()), (Grid::Utm(31), "Europe/Paris", Some(crate::photo::Service::Ign), true));
        assert!(mc.by_ranges() && !mc.tiled() && mc.far_source() == mc && mc.far_surface_only() && mc.credits().contains("© DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved"));
        assert_eq!(named.located([50.3225, 6.9320, 50.3391, 6.9521]).photo(), Some(crate::photo::Service::Rlp));
        let interlagos = named.located([-23.708, -46.703, -23.696, -46.692]);
        assert_eq!((interlagos.grid(), interlagos.time_zone(), interlagos.photo()), (Grid::Utm(23), "America/Sao_Paulo", None));
        assert_eq!(named.located([34.836, 136.528, 34.852, 136.546]).time_zone(), "Asia/Tokyo");
        assert_eq!(named.located([30.125, -97.648, 30.142, -97.628]).time_zone(), "America/Chicago");
        assert_eq!(named.located([30.0, -40.0, 30.01, -39.99]).time_zone(), "UTC");
        assert!(crate::fetch::check_bbox(interlagos, [-23.708, -46.703, -23.696, -46.692]).is_ok());
        assert_eq!((utm_zone(-180.0), utm_zone(3.16), utm_zone(6.94), utm_zone(179.99)), (1, 31, 32, 60));
        let c = mc.dtm([511_700.0, 5_189_100.0, 513_400.0, 5_191_000.0]);
        assert!(c.url.ends_with("Copernicus_DSM_COG_10_N46_00_E003_00_DEM.tif") && c.estimate < 3_000_000, "{c:?}");
    }

    #[test]
    fn wallonia_profiles_over_a_box() {
        let src = Source::WalloniaMnt;
        assert_eq!(src.grid(), Grid::Utm(31));
        assert!(src.by_profiles() && !Source::LombardiaDtm5.by_profiles());
        let c = src.dtm([711_000.0, 5_588_000.0, 713_000.0, 5_590_800.0]);
        assert_eq!(c.url, crate::profile::PROFIL);
        assert!((75_000_000..90_000_000).contains(&c.estimate), "{}", c.estimate);
        assert!(src.dsm([0.0; 4]).is_none() && !src.has_intensity() && src.far_surface_only());
        assert_eq!(src.time_zone(), "Europe/Brussels");
        assert!(crate::fetch::check_bbox(src, [50.4277, 5.9596, 50.4463, 5.9776]).is_ok());
        assert!(crate::fetch::check_bbox(src, [45.604, 9.270, 45.636, 9.299]).is_err());
        #[derive(serde::Deserialize)]
        struct T {
            terrain: Source,
        }
        assert_eq!(toml::from_str::<T>("terrain = \"wallonia_mnt\"").unwrap().terrain, src);
    }
}
