//! WGS84 latitude/longitude (OpenStreetMap) to the projected grid a
//! terrain source comes on, and back.
//!
//! Two grids so far (APE-174):
//! - the Ordnance Survey National Grid (EPSG:27700, the Environment
//!   Agency's LIDAR grid): a seven-parameter Helmert shift from WGS84 to
//!   OSGB36 and the OS transverse Mercator projection, both from the OS
//!   guide "A guide to coordinate systems in Great Britain". The Helmert
//!   shift is good to about 3-5 m (the exact OSTN15 grid shift is not
//!   used);
//! - UTM on ETRS89 (EPSG:258xx; Italy's RDN2008 / UTM, EPSG:6707/7791,
//!   and WGS84 / UTM, EPSG:326xx, are the same projection): the same
//!   transverse Mercator series on the GRS80 ellipsoid. ETRS89 is taken as
//!   WGS84: they part by well under a metre in 2026 (Europe drifts ~2.5
//!   cm a year).
//!
//! The importer measures and removes what is left by aligning the outline
//! to the terrain (see `build`).

/// Ellipsoid semi-axes [m].
struct Ellipsoid {
    a: f64,
    b: f64,
}

const WGS84: Ellipsoid = Ellipsoid { a: 6_378_137.0, b: 6_356_752.314_245 };
const AIRY1830: Ellipsoid = Ellipsoid { a: 6_377_563.396, b: 6_356_256.909 };
/// ETRS89's ellipsoid (b differs from WGS84's by 0.1 mm).
const GRS80: Ellipsoid = Ellipsoid { a: 6_378_137.0, b: 6_356_752.314_140 };

impl Ellipsoid {
    fn e2(&self) -> f64 {
        1.0 - self.b * self.b / (self.a * self.a)
    }

    fn cartesian(&self, lat: f64, lon: f64) -> [f64; 3] {
        let (phi, lam) = (lat.to_radians(), lon.to_radians());
        let nu = self.a / (1.0 - self.e2() * phi.sin().powi(2)).sqrt();
        [nu * phi.cos() * lam.cos(), nu * phi.cos() * lam.sin(), (1.0 - self.e2()) * nu * phi.sin()]
    }

    fn geodetic(&self, [x, y, z]: [f64; 3]) -> (f64, f64) {
        let e2 = self.e2();
        let p = x.hypot(y);
        let mut phi = z.atan2(p * (1.0 - e2));
        for _ in 0..10 {
            let nu = self.a / (1.0 - e2 * phi.sin().powi(2)).sqrt();
            phi = (z + e2 * nu * phi.sin()).atan2(p);
        }
        (phi.to_degrees(), y.atan2(x).to_degrees())
    }
}

/// A transverse Mercator projection (OS guide, section C): good to a
/// millimetre within a few degrees of the central meridian, which every
/// UTM zone and Great Britain's grid are.
struct TransverseMercator {
    ellipsoid: Ellipsoid,
    /// Scale on the central meridian.
    f0: f64,
    /// True origin [deg].
    lat0: f64,
    lon0: f64,
    /// Grid coordinates of the true origin [m].
    e0: f64,
    n0: f64,
}

impl TransverseMercator {
    /// Latitude/longitude [deg] on the projection's own ellipsoid to
    /// easting and northing [m].
    fn project(&self, lat: f64, lon: f64) -> (f64, f64) {
        let Ellipsoid { a, b } = self.ellipsoid;
        let (f0, lat0, lon0, n0, e0) = (self.f0, self.lat0.to_radians(), self.lon0.to_radians(), self.n0, self.e0);
        let e2 = self.ellipsoid.e2();
        let n = (a - b) / (a + b);
        let (phi, lam) = (lat.to_radians(), lon.to_radians());
        let (sin, cos, tan) = (phi.sin(), phi.cos(), phi.tan());
        let nu = a * f0 / (1.0 - e2 * sin * sin).sqrt();
        let rho = a * f0 * (1.0 - e2) / (1.0 - e2 * sin * sin).powf(1.5);
        let eta2 = nu / rho - 1.0;
        let (dp, sp) = (phi - lat0, phi + lat0);
        let m = b
            * f0
            * ((1.0 + n + 1.25 * n * n + 1.25 * n.powi(3)) * dp - (3.0 * n + 3.0 * n * n + 21.0 / 8.0 * n.powi(3)) * dp.sin() * sp.cos()
                + (15.0 / 8.0 * n * n + 15.0 / 8.0 * n.powi(3)) * (2.0 * dp).sin() * (2.0 * sp).cos()
                - 35.0 / 24.0 * n.powi(3) * (3.0 * dp).sin() * (3.0 * sp).cos());
        let i = m + n0;
        let ii = nu / 2.0 * sin * cos;
        let iii = nu / 24.0 * sin * cos.powi(3) * (5.0 - tan * tan + 9.0 * eta2);
        let iiia = nu / 720.0 * sin * cos.powi(5) * (61.0 - 58.0 * tan * tan + tan.powi(4));
        let iv = nu * cos;
        let v = nu / 6.0 * cos.powi(3) * (nu / rho - tan * tan);
        let vi = nu / 120.0 * cos.powi(5) * (5.0 - 18.0 * tan * tan + tan.powi(4) + 14.0 * eta2 - 58.0 * tan * tan * eta2);
        let dl = lam - lon0;
        (e0 + iv * dl + v * dl.powi(3) + vi * dl.powi(5), i + ii * dl * dl + iii * dl.powi(4) + iiia * dl.powi(6))
    }
}

const NATIONAL_GRID: TransverseMercator = TransverseMercator { ellipsoid: AIRY1830, f0: 0.999_601_271_7, lat0: 49.0, lon0: -2.0, e0: 400_000.0, n0: -100_000.0 };

/// The projected grid a terrain source comes on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Grid {
    /// The British National Grid (EPSG:27700); heights above Ordnance Datum.
    Osgb,
    /// UTM zone (northern hemisphere) on ETRS89.
    Utm(u8),
}

impl Grid {
    /// WGS84 latitude/longitude [deg] to (easting, northing) [m].
    pub fn to_grid(self, lat: f64, lon: f64) -> (f64, f64) {
        match self {
            Self::Osgb => {
                let (lat, lon) = wgs84_to_osgb36(lat, lon);
                NATIONAL_GRID.project(lat, lon)
            }
            Self::Utm(zone) => utm(zone).project(lat, lon),
        }
    }

    /// (easting, northing) [m] to WGS84 latitude/longitude [deg]:
    /// `to_grid` inverted by Newton's method (to well under a millimetre).
    pub fn to_wgs84(self, e: f64, n: f64) -> (f64, f64) {
        // Start from the grid's true origin, shifted roughly.
        let (mut lat, mut lon) = match self {
            Self::Osgb => (49.0 + (n + 100_000.0) / 111_200.0, -2.0 + (e - 400_000.0) / 72_000.0),
            Self::Utm(zone) => {
                let lat = n / 111_100.0;
                (lat, utm_meridian(zone) + (e - 500_000.0) / (111_300.0 * lat.to_radians().cos().max(0.2)))
            }
        };
        for _ in 0..10 {
            let (e0, n0) = self.to_grid(lat, lon);
            let h = 1e-6;
            let (e_lat, n_lat) = self.to_grid(lat + h, lon);
            let (e_lon, n_lon) = self.to_grid(lat, lon + h);
            let j = [[(e_lat - e0) / h, (e_lon - e0) / h], [(n_lat - n0) / h, (n_lon - n0) / h]];
            let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
            let (de, dn) = (e - e0, n - n0);
            lat += (j[1][1] * de - j[0][1] * dn) / det;
            lon += (j[0][0] * dn - j[1][0] * de) / det;
        }
        (lat, lon)
    }

    /// Where a track whose frame starts at grid point (e, n) is: latitude and
    /// longitude [deg], and the bearing of true north in the grid (clockwise
    /// from grid north, the track's +y) [deg].
    pub fn place(self, e: f64, n: f64) -> ([f64; 2], f64) {
        let (lat, lon) = self.to_wgs84(e, n);
        let (e1, n1) = self.to_grid(lat + 0.01, lon);
        ([lat, lon], (e1 - e).atan2(n1 - n).to_degrees())
    }

    /// Whether a GeoTIFF's EPSG code is this grid.
    pub fn is_epsg(self, epsg: u32) -> bool {
        match self {
            Self::Osgb => epsg == 27700,
            // ETRS89 / UTM, WGS84 / UTM, and Italy's RDN2008 / UTM 32-34N
            // (6707-6709, and 7791-7793 with east-north axes).
            Self::Utm(z) => {
                let z = u32::from(z);
                epsg == 25800 + z
                    || epsg == 32600 + z
                    || ((32..=34).contains(&z) && (epsg == 6707 + z - 32 || epsg == 7791 + z - 32))
            }
        }
    }

    /// The grid's name, for messages and file headers.
    pub fn name(self) -> String {
        match self {
            Self::Osgb => "the British National Grid (EPSG:27700)".into(),
            Self::Utm(z) => format!("ETRS89 / UTM zone {z}N (EPSG:258{z:02})"),
        }
    }
}

/// UTM zone's central meridian [deg].
fn utm_meridian(zone: u8) -> f64 {
    6.0 * f64::from(zone) - 183.0
}

fn utm(zone: u8) -> TransverseMercator {
    TransverseMercator { ellipsoid: GRS80, f0: 0.9996, lat0: 0.0, lon0: utm_meridian(zone), e0: 500_000.0, n0: 0.0 }
}

/// WGS84 to OSGB36 latitude/longitude [deg] (Helmert, OS guide table 4).
pub fn wgs84_to_osgb36(lat: f64, lon: f64) -> (f64, f64) {
    let [x, y, z] = WGS84.cartesian(lat, lon);
    let (tx, ty, tz, s) = (-446.448, 125.157, -542.060, 20.4894e-6);
    let [rx, ry, rz] = [-0.1502f64, -0.2470, -0.8421].map(|arcsec| (arcsec / 3600.0).to_radians());
    let shifted = [
        tx + (1.0 + s) * x - rz * y + ry * z,
        ty + rz * x + (1.0 + s) * y - rx * z,
        tz - ry * x + rx * y + (1.0 + s) * z,
    ];
    AIRY1830.geodetic(shifted)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grid_to_wgs84_inverts_and_true_north_leans_west_east_of_2_w() {
        for (lat, lon) in [(51.3567, 0.2625), (53.1797, -2.6143), (52.4, -1.5), (50.1, -5.5)] {
            let (e, n) = Grid::Osgb.to_grid(lat, lon);
            let (lat2, lon2) = Grid::Osgb.to_wgs84(e, n);
            assert!((lat - lat2).abs() < 1e-8 && (lon - lon2).abs() < 1e-8, "{lat} {lon} -> {lat2} {lon2}");
        }
        // Convergence: about (lon + 2) sin(lat) deg, true north west of
        // grid north east of the central meridian and east of it to the west.
        let (_, kent) = Grid::Osgb.place(557_450.4, 164_775.6);
        assert!((kent + 2.26 * 51.36f64.to_radians().sin()).abs() < 0.05, "{kent}");
        let (_, cornwall) = Grid::Osgb.place(150_000.0, 30_000.0);
        assert!(cornwall > 2.0, "{cornwall}");
    }

    /// The OS guide's worked example (C.1): 52deg 39' 27.2531" N,
    /// 1deg 43' 4.5177" E on OSGB36 is E 651409.903, N 313177.270.
    #[test]
    fn projection_matches_the_os_worked_example() {
        let lat = 52.0 + 39.0 / 60.0 + 27.2531 / 3600.0;
        let lon = 1.0 + 43.0 / 60.0 + 4.5177 / 3600.0;
        let (e, n) = NATIONAL_GRID.project(lat, lon);
        assert!((e - 651_409.903).abs() < 2e-3 && (n - 313_177.270).abs() < 2e-3, "{e:.3} {n:.3}");
    }

    /// The Helmert shift moves points by the known ~100 m between the
    /// datums, and the cartesian round trip is exact.
    #[test]
    fn datum_shift_is_the_right_size() {
        let (lat, lon) = (51.3597, 0.2590);
        let (la, lo) = wgs84_to_osgb36(lat, lon);
        let metres = ((la - lat) * 111_200.0).hypot((lo - lon) * 111_200.0 * lat.to_radians().cos());
        assert!((80.0..140.0).contains(&metres), "shift {metres:.1} m");
        let back = WGS84.geodetic(WGS84.cartesian(lat, lon));
        assert!((back.0 - lat).abs() < 1e-11 && (back.1 - lon).abs() < 1e-11);
        // Brands Hatch is near TQ 574 646 on the grid.
        let (e, n) = Grid::Osgb.to_grid(lat, lon);
        assert!((e - 557_400.0).abs() < 300.0 && (n - 164_600.0).abs() < 300.0, "{e:.0} {n:.0}");
    }

    /// UTM: on the central meridian the northing is 0.9996 x the meridian
    /// arc (GRS80, 45 N: 4 984 944.378 m) and the easting 500 km; east and
    /// west of it mirror; the inverse round-trips.
    #[test]
    fn utm_meridian_arc_symmetry_and_round_trip() {
        let (e, n) = Grid::Utm(32).to_grid(45.0, 9.0);
        assert!((e - 500_000.0).abs() < 1e-6 && (n - 0.9996 * 4_984_944.378).abs() < 2e-3, "{e:.3} {n:.3}");
        let (ee, ne) = Grid::Utm(32).to_grid(45.6, 9.3);
        let (ew, nw) = Grid::Utm(32).to_grid(45.6, 8.7);
        assert!((ee - 500_000.0 + ew - 500_000.0).abs() < 1e-6 && (ne - nw).abs() < 1e-6);
        // 0.3 deg of longitude at 45.6 N is ~23.4 km.
        assert!((ee - 500_000.0 - 23_400.0).abs() < 100.0, "{ee:.0}");
        for (lat, lon) in [(45.6156, 9.2811), (45.0, 7.5), (46.5, 11.9)] {
            let (e, n) = Grid::Utm(32).to_grid(lat, lon);
            let (lat2, lon2) = Grid::Utm(32).to_wgs84(e, n);
            assert!((lat - lat2).abs() < 1e-8 && (lon - lon2).abs() < 1e-8, "{lat} {lon} -> {lat2} {lon2}");
        }
        // Monza, east of 9 E: true north leans west of grid north by about
        // (lon - 9) sin(lat) = 0.20 deg.
        let (e, n) = Grid::Utm(32).to_grid(45.6156, 9.2811);
        let ([lat, lon], north) = Grid::Utm(32).place(e, n);
        assert!((lat - 45.6156).abs() < 1e-8 && (lon - 9.2811).abs() < 1e-8);
        assert!((north + 0.2811 * 45.6156f64.to_radians().sin()).abs() < 0.01, "{north}");
    }

    #[test]
    fn epsg_codes() {
        assert!(Grid::Osgb.is_epsg(27700) && !Grid::Osgb.is_epsg(25832));
        for code in [25832, 32632, 6707, 7791] {
            assert!(Grid::Utm(32).is_epsg(code), "{code}");
        }
        assert!(!Grid::Utm(32).is_epsg(25833) && !Grid::Utm(32).is_epsg(6708) && !Grid::Utm(32).is_epsg(27700));
        assert!(Grid::Utm(33).is_epsg(6708) && Grid::Utm(33).is_epsg(25833));
    }
}
