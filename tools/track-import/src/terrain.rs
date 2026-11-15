//! Terrain sources (APE-174): who serves a recipe's ground heights, on
//! which grid, where, and under which licence. The recipe names one with
//! `terrain = "..."`; the default is the Environment Agency's, which every
//! English circuit so far has used.
//!
//! A source gives `fetch` the terrain (DTM) download for a grid box and,
//! where it has one, the first-return surface (DSM) for the scenery; the
//! build its grid, height datum and credits. The LiDAR intensity tiles
//! (asphalt edges) and the far land (`[far]`) are the Environment
//! Agency's alone so far.
//!
//! Italy (Monza): Regione Lombardia's DTM 5 m, from the region's ArcGIS
//! ImageServer (`exportImage` over a box, an LZW GeoTIFF of floats on
//! WGS84 / UTM 32N). Heights only: 5 m does not show the asphalt's edges
//! (OpenStreetMap's grass edges, or the recipe's `width`, do), and it has
//! no surface model, so no measured scenery. The national ministry's 1 m
//! LiDAR (DTM and first-return DSM, CC BY 4.0) covers Monza too, but only
//! through a queued download job, not a plain request.
//!
//! Belgium (Spa-Francorchamps, APE-199): the Service public de Wallonie's
//! 1 m LiDAR terrain (Relief de la Wallonie, MNT 2013-2014), fetched as
//! rows of heights from its profile service (see `profile`) on WGS84 /
//! UTM 31N. Heights only, like Lombardy's: no surface model is served.

use crate::grid::Grid;
use serde::Deserialize;

/// A terrain source.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Source {
    /// England: the Environment Agency LIDAR Composite DTM 2022 and First
    /// Return DSM, 1 m, from their WCS, on the British National Grid.
    #[default]
    EnvironmentAgency,
    /// Lombardy: Regione Lombardia DTM 5x5 (2015 edition), 5 m, from the
    /// region's ImageServer, on WGS84 / UTM 32N (EPSG:32632). CC BY 4.0.
    LombardiaDtm5,
    /// Wallonia: the Service public de Wallonie's MNT 2013-2014, 1 m, as
    /// rows of heights every 2 m from its profile service, on WGS84 / UTM
    /// 31N (EPSG:32631). CC BY 4.0.
    WalloniaMnt,
}

/// Regione Lombardia's ImageServer for its DTM 5 m.
pub const LOMBARDIA_DTM5: &str = "https://www.cartografia.servizirl.it/arcgis2/rest/services/BaseMap/DTM5_RL_img/ImageServer";
/// Its cell [m].
pub const LOMBARDIA_CELL: f64 = 5.0;

/// `exportImage` of the Lombardia DTM over a UTM 32N box at its own 5 m
/// cells (nearest neighbour: the stored heights, not resampled), as an
/// LZW GeoTIFF of 32-bit floats with -9999 where there is no data.
pub fn lombardia_url([e0, n0, e1, n1]: [f64; 4]) -> String {
    let (w, h) = (((e1 - e0) / LOMBARDIA_CELL).round(), ((n1 - n0) / LOMBARDIA_CELL).round());
    format!(
        "{LOMBARDIA_DTM5}/exportImage?bbox={e0:.0},{n0:.0},{e1:.0},{n1:.0}&bboxSR=32632&imageSR=32632&size={w:.0},{h:.0}&format=tiff&pixelType=F32&noData=-9999&compression=LZW&interpolation=RSP_NearestNeighbor&f=image"
    )
}

/// One terrain file a source serves for a grid box.
#[derive(Debug, Clone)]
pub struct Coverage {
    pub what: &'static str,
    pub url: String,
    /// Rough size [bytes].
    pub estimate: u64,
}

impl Source {
    /// The grid its rasters come on.
    pub fn grid(self) -> Grid {
        match self {
            Self::EnvironmentAgency => Grid::Osgb,
            Self::LombardiaDtm5 => Grid::Utm(32),
            Self::WalloniaMnt => Grid::Utm(31),
        }
    }

    /// Where it has data, roughly: [south, west, north, east] [deg], and
    /// the area's name for messages.
    pub fn region(self) -> ([f64; 4], &'static str) {
        match self {
            Self::EnvironmentAgency => ([49.0, -9.0, 61.0, 2.5], "Great Britain"),
            Self::LombardiaDtm5 => ([44.6, 8.4, 46.7, 11.5], "Lombardy"),
            Self::WalloniaMnt => ([49.45, 2.8, 50.85, 6.45], "Wallonia"),
        }
    }

    /// The terrain (bare ground) over a grid box [e0, n0, e1, n1].
    pub fn dtm(self, g: [f64; 4]) -> Coverage {
        let cells = (g[2] - g[0]) * (g[3] - g[1]);
        match self {
            // About 5 bytes a pixel as the WCS serves it (the 2100 x 2000
            // Brands Hatch tile is 21 MB).
            Self::EnvironmentAgency => {
                Coverage { what: "terrain (EA LIDAR DTM 1 m, GeoTIFF)", url: crate::fetch::dtm_url(g), estimate: (cells * 5.0) as u64 }
            }
            // LZW floats: ~4.4 bytes a 5 m cell (a 40 x 40 test was 7 KB).
            Self::LombardiaDtm5 => Coverage {
                what: "terrain (Regione Lombardia DTM 5 m, LZW GeoTIFF)",
                url: lombardia_url(g),
                estimate: (cells / (LOMBARDIA_CELL * LOMBARDIA_CELL) * 4.5) as u64,
            },
            // Rows of heights as JSON, ~59 bytes a sample; written out as
            // a 4-byte-a-sample GeoTIFF.
            Self::WalloniaMnt => Coverage {
                what: "terrain (SPW MNT 2013-2014 1 m, rows of heights every 2 m from the Profil service, written as a GeoTIFF)",
                url: crate::profile::PROFIL.into(),
                estimate: (cells / (crate::profile::CELL * crate::profile::CELL) * crate::profile::ANSWER_BYTES) as u64,
            },
        }
    }

    /// The first-return surface (tree tops, roofs) over the same box, if
    /// the source has one.
    pub fn dsm(self, g: [f64; 4]) -> Option<Coverage> {
        let cells = (g[2] - g[0]) * (g[3] - g[1]);
        match self {
            Self::EnvironmentAgency => Some(Coverage {
                what: "surface (EA LIDAR first return DSM 1 m, GeoTIFF)",
                url: crate::fetch::dsm_url(g),
                estimate: (cells * 5.0) as u64,
            }),
            Self::LombardiaDtm5 | Self::WalloniaMnt => None,
        }
    }

    /// Whether the terrain comes as rows from a profile service (many
    /// requests, assembled into a GeoTIFF) rather than as one GeoTIFF.
    pub fn by_profiles(self) -> bool {
        self == Self::WalloniaMnt
    }

    /// What its heights are measured from.
    pub fn datum(self) -> &'static str {
        match self {
            Self::EnvironmentAgency => "Ordnance Datum",
            // Italy's levelling datum (Genova 1942); the region's heights
            // are orthometric.
            Self::LombardiaDtm5 => "mean sea level",
            // Belgium's DNG/TAW levelling datum: about 2.3 m below mean
            // sea level (Amsterdam Ordnance Datum).
            Self::WalloniaMnt => "the Ostend datum (DNG/TAW)",
        }
    }

    /// The licence line `fetch` prints.
    pub fn licence_line(self) -> &'static str {
        match self {
            Self::EnvironmentAgency => "Environment Agency LiDAR under the Open Government Licence v3.0",
            Self::LombardiaDtm5 => "Regione Lombardia DTM 5 m under CC BY 4.0 (credit: Regione Lombardia)",
            Self::WalloniaMnt => "SPW Relief de la Wallonie MNT 2013-2014 under CC BY 4.0 (credit: Service public de Wallonie)",
        }
    }

    /// The terrain's credit in the track library.
    pub fn credits(self) -> String {
        match self {
            Self::EnvironmentAgency => format!(
                "Terrain: Environment Agency LIDAR Composite DTM {EA_DTM_YEAR}, 1 m (c) Environment Agency copyright and/or database right {EA_DTM_YEAR}."
            ),
            Self::LombardiaDtm5 => "Terrain: Regione Lombardia DTM 5x5 (2015 edition), 5 m (c) Regione Lombardia, CC BY 4.0.".into(),
            Self::WalloniaMnt => "Terrain: Service public de Wallonie (SPW), Relief de la Wallonie - Modele Numerique de Terrain (MNT) 2013-2014, 1 m, sampled every 2 m, CC BY 4.0.".into(),
        }
    }

    /// The terrain data's licence, for the track library.
    pub fn licence(self) -> &'static str {
        match self {
            Self::EnvironmentAgency => "Open Government Licence v3.0",
            Self::LombardiaDtm5 => "Creative Commons Attribution 4.0 (Regione Lombardia)",
            Self::WalloniaMnt => "Creative Commons Attribution 4.0 (Service public de Wallonie)",
        }
    }

    /// The local clocks' time zone (IANA name).
    pub fn time_zone(self) -> &'static str {
        match self {
            Self::EnvironmentAgency => "Europe/London",
            Self::LombardiaDtm5 => "Europe/Rome",
            Self::WalloniaMnt => "Europe/Brussels",
        }
    }

    /// Whether it has the LiDAR intensity tiles and the far land's coarse
    /// grids (the Environment Agency's alone so far).
    pub fn has_intensity_and_far(self) -> bool {
        self == Self::EnvironmentAgency
    }
}

/// Year of the Environment Agency LIDAR Composite DTM the WCS serves.
pub const EA_DTM_YEAR: &str = "2022";

#[cfg(test)]
mod tests {
    use super::*;

    /// Monza: the box goes to the ImageServer at 5 m cells, nearest
    /// neighbour, as LZW floats; the region and grid are Lombardy's.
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
        // 660 x 880 cells: ~2.6 MB.
        assert!((2_000_000..3_000_000).contains(&c.estimate), "{}", c.estimate);
        assert!(src.dsm(g).is_none() && !src.has_intensity_and_far());
        assert_eq!(src.time_zone(), "Europe/Rome");
        assert!(crate::fetch::check_bbox(src, [45.604, 9.270, 45.636, 9.299]).is_ok());
        assert!(crate::fetch::check_bbox(src, [51.356, 0.255, 51.3615, 0.266]).is_err());
        #[derive(serde::Deserialize)]
        struct T {
            terrain: Source,
        }
        assert_eq!(toml::from_str::<T>("terrain = \"lombardia_dtm5\"").unwrap().terrain, src);
    }

    /// Spa: rows from the profile service on UTM 31N, inside Wallonia,
    /// sized by the JSON the answers take.
    #[test]
    fn wallonia_profiles_over_a_box() {
        let src = Source::WalloniaMnt;
        assert_eq!(src.grid(), Grid::Utm(31));
        assert!(src.by_profiles() && !Source::LombardiaDtm5.by_profiles());
        // 2 x 2.8 km at 2 m: 1.4 M samples, ~83 MB of answers.
        let c = src.dtm([711_000.0, 5_588_000.0, 713_000.0, 5_590_800.0]);
        assert_eq!(c.url, crate::profile::PROFIL);
        assert!((75_000_000..90_000_000).contains(&c.estimate), "{}", c.estimate);
        assert!(src.dsm([0.0; 4]).is_none() && !src.has_intensity_and_far());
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
