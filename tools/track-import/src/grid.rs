struct Ellipsoid {
    a: f64,
    b: f64,
}

const WGS84: Ellipsoid = Ellipsoid { a: 6_378_137.0, b: 6_356_752.314_245 };
const AIRY1830: Ellipsoid = Ellipsoid { a: 6_377_563.396, b: 6_356_256.909 };
const GRS80: Ellipsoid = Ellipsoid { a: 6_378_137.0, b: 6_356_752.314_140 };
const BESSEL1841: Ellipsoid = Ellipsoid { a: 6_377_397.155, b: 6_377_397.155 * (1.0 - 1.0 / 299.152_812_8) };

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

struct TransverseMercator {
    ellipsoid: Ellipsoid,
    f0: f64,
    lat0: f64,
    lon0: f64,
    e0: f64,
    n0: f64,
}

impl TransverseMercator {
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

struct ObliqueStereographic {
    ellipsoid: Ellipsoid,
    k0: f64,
    lat0: f64,
    lon0: f64,
    e0: f64,
    n0: f64,
}

impl ObliqueStereographic {
    fn project(&self, lat: f64, lon: f64) -> (f64, f64) {
        let Ellipsoid { a, .. } = self.ellipsoid;
        let e2 = self.ellipsoid.e2();
        let e = e2.sqrt();
        let (phi0, lam0) = (self.lat0.to_radians(), self.lon0.to_radians());
        let s0 = phi0.sin();
        let rho0 = a * (1.0 - e2) / (1.0 - e2 * s0 * s0).powf(1.5);
        let nu0 = a / (1.0 - e2 * s0 * s0).sqrt();
        let r = (rho0 * nu0).sqrt();
        let n = (1.0 + e2 * phi0.cos().powi(4) / (1.0 - e2)).sqrt();
        let w = |phi: f64| {
            let s = phi.sin();
            (((1.0 + s) / (1.0 - s)) * ((1.0 - e * s) / (1.0 + e * s)).powf(e)).powf(n)
        };
        let w1 = w(phi0);
        let sin_chi00 = (w1 - 1.0) / (w1 + 1.0);
        let c = (n + s0) * (1.0 - sin_chi00) / ((n - s0) * (1.0 + sin_chi00));
        let w2 = c * w1;
        let chi0 = ((w2 - 1.0) / (w2 + 1.0)).asin();
        let (phi, lam) = (lat.to_radians(), lon.to_radians());
        let dl = n * (lam - lam0);
        let wp = c * w(phi);
        let chi = ((wp - 1.0) / (wp + 1.0)).asin();
        let b = 1.0 + chi.sin() * chi0.sin() + chi.cos() * chi0.cos() * dl.cos();
        let k = 2.0 * r * self.k0 / b;
        (self.e0 + k * chi.cos() * dl.sin(), self.n0 + k * (chi.sin() * chi0.cos() - chi.cos() * chi0.sin() * dl.cos()))
    }
}

const RD_NEW: ObliqueStereographic = ObliqueStereographic {
    ellipsoid: BESSEL1841,
    k0: 0.999_907_9,
    lat0: 52.0 + 9.0 / 60.0 + 22.178 / 3600.0,
    lon0: 5.0 + 23.0 / 60.0 + 15.5 / 3600.0,
    e0: 155_000.0,
    n0: 463_000.0,
};

const NATIONAL_GRID: TransverseMercator = TransverseMercator { ellipsoid: AIRY1830, f0: 0.999_601_271_7, lat0: 49.0, lon0: -2.0, e0: 400_000.0, n0: -100_000.0 };

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Grid {
    Osgb,
    Utm(u8),
    Rd,
}

impl Grid {
    pub fn to_grid(self, lat: f64, lon: f64) -> (f64, f64) {
        match self {
            Self::Osgb => {
                let (lat, lon) = wgs84_to_osgb36(lat, lon);
                NATIONAL_GRID.project(lat, lon)
            }
            Self::Utm(zone) => utm(zone).project(lat, lon),
            Self::Rd => {
                let (lat, lon) = wgs84_to_amersfoort(lat, lon);
                RD_NEW.project(lat, lon)
            }
        }
    }

    pub fn to_wgs84(self, e: f64, n: f64) -> (f64, f64) {
        let (mut lat, mut lon) = match self {
            Self::Osgb => (49.0 + (n + 100_000.0) / 111_200.0, -2.0 + (e - 400_000.0) / 72_000.0),
            Self::Utm(zone) => {
                let lat = n / 111_100.0;
                (lat, utm_meridian(zone) + (e - 500_000.0) / (111_300.0 * lat.to_radians().cos().max(0.2)))
            }
            Self::Rd => (RD_NEW.lat0 + (n - 463_000.0) / 111_200.0, RD_NEW.lon0 + (e - 155_000.0) / 68_000.0),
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

    pub fn place(self, e: f64, n: f64) -> ([f64; 2], f64) {
        let (lat, lon) = self.to_wgs84(e, n);
        let (e1, n1) = self.to_grid(lat + 0.01, lon);
        ([lat, lon], (e1 - e).atan2(n1 - n).to_degrees())
    }

    pub fn is_epsg(self, epsg: u32) -> bool {
        match self {
            Self::Osgb => epsg == 27700,
            Self::Utm(z) => {
                let z = u32::from(z);
                epsg == 25800 + z
                    || epsg == 32600 + z
                    || ((32..=34).contains(&z) && (epsg == 6707 + z - 32 || epsg == 7791 + z - 32))
            }
            Self::Rd => epsg == 28992,
        }
    }

    pub fn epsg(self) -> u32 {
        match self {
            Self::Osgb => 27700,
            Self::Utm(z) => 25800 + u32::from(z),
            Self::Rd => 28992,
        }
    }

    pub fn name(self) -> String {
        match self {
            Self::Osgb => "the British National Grid (EPSG:27700)".into(),
            Self::Utm(z) => format!("ETRS89 / UTM zone {z}N (EPSG:258{z:02})"),
            Self::Rd => "the Dutch grid, Amersfoort / RD New (EPSG:28992)".into(),
        }
    }
}

fn utm_meridian(zone: u8) -> f64 {
    6.0 * f64::from(zone) - 183.0
}

fn utm(zone: u8) -> TransverseMercator {
    TransverseMercator { ellipsoid: GRS80, f0: 0.9996, lat0: 0.0, lon0: utm_meridian(zone), e0: 500_000.0, n0: 0.0 }
}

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

pub fn wgs84_to_amersfoort(lat: f64, lon: f64) -> (f64, f64) {
    let [x, y, z] = WGS84.cartesian(lat, lon);
    let (tx, ty, tz, s) = (565.417, 50.3319, 465.552, 4.0725e-6);
    let [rx, ry, rz] = [-0.398957f64, 0.343988, -1.8774].map(|arcsec| -(arcsec / 3600.0).to_radians());
    let [x, y, z] = [x - tx, y - ty, z - tz].map(|v| v / (1.0 + s));
    let shifted = [x - rz * y + ry * z, rz * x + y - rx * z, -ry * x + rx * y + z];
    BESSEL1841.geodetic(shifted)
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
        let (_, kent) = Grid::Osgb.place(557_450.4, 164_775.6);
        assert!((kent + 2.26 * 51.36f64.to_radians().sin()).abs() < 0.05, "{kent}");
        let (_, cornwall) = Grid::Osgb.place(150_000.0, 30_000.0);
        assert!(cornwall > 2.0, "{cornwall}");
    }

    #[test]
    fn projection_matches_the_os_worked_example() {
        let lat = 52.0 + 39.0 / 60.0 + 27.2531 / 3600.0;
        let lon = 1.0 + 43.0 / 60.0 + 4.5177 / 3600.0;
        let (e, n) = NATIONAL_GRID.project(lat, lon);
        assert!((e - 651_409.903).abs() < 2e-3 && (n - 313_177.270).abs() < 2e-3, "{e:.3} {n:.3}");
    }

    #[test]
    fn datum_shift_is_the_right_size() {
        let (lat, lon) = (51.3597, 0.2590);
        let (la, lo) = wgs84_to_osgb36(lat, lon);
        let metres = ((la - lat) * 111_200.0).hypot((lo - lon) * 111_200.0 * lat.to_radians().cos());
        assert!((80.0..140.0).contains(&metres), "shift {metres:.1} m");
        let back = WGS84.geodetic(WGS84.cartesian(lat, lon));
        assert!((back.0 - lat).abs() < 1e-11 && (back.1 - lon).abs() < 1e-11);
        let (e, n) = Grid::Osgb.to_grid(lat, lon);
        assert!((e - 557_400.0).abs() < 300.0 && (n - 164_600.0).abs() < 300.0, "{e:.0} {n:.0}");
    }

    #[test]
    fn utm_meridian_arc_symmetry_and_round_trip() {
        let (e, n) = Grid::Utm(32).to_grid(45.0, 9.0);
        assert!((e - 500_000.0).abs() < 1e-6 && (n - 0.9996 * 4_984_944.378).abs() < 2e-3, "{e:.3} {n:.3}");
        let (ee, ne) = Grid::Utm(32).to_grid(45.6, 9.3);
        let (ew, nw) = Grid::Utm(32).to_grid(45.6, 8.7);
        assert!((ee - 500_000.0 + ew - 500_000.0).abs() < 1e-6 && (ne - nw).abs() < 1e-6);
        assert!((ee - 500_000.0 - 23_400.0).abs() < 100.0, "{ee:.0}");
        for (lat, lon) in [(45.6156, 9.2811), (45.0, 7.5), (46.5, 11.9)] {
            let (e, n) = Grid::Utm(32).to_grid(lat, lon);
            let (lat2, lon2) = Grid::Utm(32).to_wgs84(e, n);
            assert!((lat - lat2).abs() < 1e-8 && (lon - lon2).abs() < 1e-8, "{lat} {lon} -> {lat2} {lon2}");
        }
        let (e, n) = Grid::Utm(32).to_grid(45.6156, 9.2811);
        let ([lat, lon], north) = Grid::Utm(32).place(e, n);
        assert!((lat - 45.6156).abs() < 1e-8 && (lon - 9.2811).abs() < 1e-8);
        assert!((north + 0.2811 * 45.6156f64.to_radians().sin()).abs() < 0.01, "{north}");
    }

    #[test]
    fn rd_projection_matches_the_iogp_worked_example() {
        let (e, n) = RD_NEW.project(53.0, 6.0);
        assert!((e - 196_105.283).abs() < 1e-3 && (n - 557_057.739).abs() < 1e-3, "{e:.3} {n:.3}");
        let (e, n) = RD_NEW.project(RD_NEW.lat0, RD_NEW.lon0);
        assert!((e - 155_000.0).abs() < 1e-6 && (n - 463_000.0).abs() < 1e-6, "{e:.6} {n:.6}");
    }

    #[test]
    fn rd_from_wgs84_round_trip_and_convergence() {
        let (e, n) = Grid::Rd.to_grid(52.155_174_40, 5.387_206_21);
        assert!((e - 155_000.0).hypot(n - 463_000.0) < 1.0, "{e:.2} {n:.2}");
        let (la, lo) = wgs84_to_amersfoort(52.155_174_40, 5.387_206_21);
        let metres = ((la - 52.155_174_40) * 111_200.0).hypot((lo - 5.387_206_21) * 68_000.0);
        assert!((80.0..140.0).contains(&metres), "shift {metres:.1} m");
        for (lat, lon, re, rn) in [
            (52.389_47, 4.542_88, 97_523.678, 489_403.200),
            (52.384_370_1, 4.538_723_9, 97_234.121, 488_839.091),
            (52.391_834_8, 4.553_056_5, 98_219.436, 489_658.284),
        ] {
            let (e, n) = Grid::Rd.to_grid(lat, lon);
            assert!((e - re).hypot(n - rn) < 0.5, "{lat} {lon}: {e:.3} {n:.3} vs {re} {rn}: {:.3} m", (e - re).hypot(n - rn));
        }
        for (lat, lon) in [(52.389_47, 4.542_88), (53.4, 6.9), (50.8, 5.7), (52.0, 3.5)] {
            let (e, n) = Grid::Rd.to_grid(lat, lon);
            let (lat2, lon2) = Grid::Rd.to_wgs84(e, n);
            assert!((lat - lat2).abs() < 1e-8 && (lon - lon2).abs() < 1e-8, "{lat} {lon} -> {lat2} {lon2}");
        }
        let (e, n) = Grid::Rd.to_grid(52.389_47, 4.542_88);
        let ([lat, lon], north) = Grid::Rd.place(e, n);
        assert!((lat - 52.389_47).abs() < 1e-8 && (lon - 4.542_88).abs() < 1e-8);
        assert!((north - 0.67).abs() < 0.03, "{north}");
    }

    #[test]
    fn epsg_codes() {
        assert!(Grid::Osgb.is_epsg(27700) && !Grid::Osgb.is_epsg(25832));
        for code in [25832, 32632, 6707, 7791] {
            assert!(Grid::Utm(32).is_epsg(code), "{code}");
        }
        assert!(!Grid::Utm(32).is_epsg(25833) && !Grid::Utm(32).is_epsg(6708) && !Grid::Utm(32).is_epsg(27700));
        assert!(Grid::Utm(33).is_epsg(6708) && Grid::Utm(33).is_epsg(25833));
        assert!(Grid::Rd.is_epsg(28992) && !Grid::Rd.is_epsg(25831) && !Grid::Utm(31).is_epsg(28992));
    }
}
