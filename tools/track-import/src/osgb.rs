//! WGS84 latitude/longitude (OpenStreetMap) to the Ordnance Survey National
//! Grid (EPSG:27700, the Environment Agency's LIDAR grid).
//!
//! A seven-parameter Helmert shift from WGS84 to OSGB36 and the OS
//! transverse Mercator projection, both from the OS guide "A guide to
//! coordinate systems in Great Britain". The Helmert shift is good to
//! about 3-5 m (the exact OSTN15 grid shift is not used); the importer
//! measures and removes what is left by aligning the outline to the LiDAR
//! terrain (see `build`).

/// Ellipsoid semi-axes [m].
struct Ellipsoid {
    a: f64,
    b: f64,
}

const WGS84: Ellipsoid = Ellipsoid { a: 6_378_137.0, b: 6_356_752.314_245 };
const AIRY1830: Ellipsoid = Ellipsoid { a: 6_377_563.396, b: 6_356_256.909 };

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

/// OSGB36 latitude/longitude [deg] to National Grid easting and northing
/// [m] (OS guide, transverse Mercator, section C).
pub fn osgb36_to_grid(lat: f64, lon: f64) -> (f64, f64) {
    let Ellipsoid { a, b } = AIRY1830;
    let (f0, lat0, lon0, n0, e0) = (0.999_601_271_7, 49.0f64.to_radians(), (-2.0f64).to_radians(), -100_000.0, 400_000.0);
    let e2 = AIRY1830.e2();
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

/// WGS84 latitude/longitude [deg] to National Grid (easting, northing) [m].
pub fn wgs84_to_grid(lat: f64, lon: f64) -> (f64, f64) {
    let (lat, lon) = wgs84_to_osgb36(lat, lon);
    osgb36_to_grid(lat, lon)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The OS guide's worked example (C.1): 52deg 39' 27.2531" N,
    /// 1deg 43' 4.5177" E on OSGB36 is E 651409.903, N 313177.270.
    #[test]
    fn projection_matches_the_os_worked_example() {
        let lat = 52.0 + 39.0 / 60.0 + 27.2531 / 3600.0;
        let lon = 1.0 + 43.0 / 60.0 + 4.5177 / 3600.0;
        let (e, n) = osgb36_to_grid(lat, lon);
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
        let (e, n) = wgs84_to_grid(lat, lon);
        assert!((e - 557_400.0).abs() < 300.0 && (n - 164_600.0).abs() < 300.0, "{e:.0} {n:.0}");
    }
}
