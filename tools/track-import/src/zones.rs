//! The local clocks' time zone by place (APE-419), for a circuit no
//! national terrain source holds (Copernicus GLO-30 anywhere): the library
//! entry's `time_zone`, which `drive` sets the sun by
//! (`apex_render::sun::ZONES` knows each name and its summer time).
//!
//! Rough boxes [south, west, north, east] [deg], the first that holds the
//! point wins: the borders between zones of one rule (central Europe's,
//! say) are not followed closely, as either name gives the same clocks;
//! those between zones whose clocks differ are kept off the circuits. A
//! place in no box keeps UTC: check the library entry after an import.

/// Zones and their boxes, most particular first.
const BOXES: &[(&str, [f64; 4])] = &[
    // Europe (where no national source holds a circuit).
    ("Europe/Monaco", [43.72, 7.40, 43.76, 7.44]),
    ("Europe/Lisbon", [36.9, -9.6, 42.2, -7.4]),
    ("Europe/Madrid", [35.9, -9.4, 43.8, -1.8]),
    ("Europe/Madrid", [35.9, -1.8, 42.8, 4.4]),
    ("Europe/Dublin", [51.4, -10.7, 55.5, -5.9]),
    ("Europe/London", [49.8, -8.7, 60.9, 1.8]),
    ("Europe/Helsinki", [59.7, 21.0, 70.1, 31.6]),
    ("Europe/Riga", [55.6, 20.9, 58.1, 28.3]),
    ("Europe/Athens", [34.8, 19.3, 41.8, 26.6]),
    ("Europe/Istanbul", [35.8, 26.0, 42.2, 44.9]),
    ("Europe/Bucharest", [43.6, 20.2, 48.3, 29.7]),
    ("Europe/Kyiv", [44.3, 22.1, 52.4, 40.2]),
    ("Europe/Moscow", [41.1, 27.3, 70.0, 60.0]),
    ("Europe/Zurich", [45.8, 5.95, 47.8, 10.5]),
    ("Europe/Vienna", [46.4, 12.7, 48.6, 17.2]),
    ("Europe/Prague", [48.5, 12.1, 50.25, 18.9]),
    ("Europe/Prague", [50.25, 13.5, 51.06, 17.0]),
    ("Europe/Bratislava", [47.95, 16.8, 49.6, 19.0]),
    ("Europe/Budapest", [45.7, 16.1, 48.6, 22.9]),
    ("Europe/Warsaw", [49.0, 14.1, 54.9, 24.2]),
    ("Europe/Copenhagen", [54.5, 8.0, 57.8, 12.7]),
    ("Europe/Oslo", [57.9, 4.5, 64.0, 12.5]),
    ("Europe/Stockholm", [55.3, 10.9, 69.1, 24.2]),
    ("Europe/Amsterdam", [50.75, 3.3, 53.6, 7.25]),
    ("Europe/Luxembourg", [49.44, 5.73, 50.19, 6.53]),
    ("Europe/Brussels", [49.45, 2.5, 51.5, 6.4]),
    ("Europe/Paris", [41.3, -5.2, 49.0, 8.25]),
    ("Europe/Paris", [49.0, -5.2, 51.1, 6.5]),
    ("Europe/Rome", [35.4, 6.6, 47.1, 18.6]),
    ("Europe/Berlin", [47.2, 5.8, 55.1, 15.1]),
    // North America.
    ("America/Phoenix", [31.3, -114.8, 37.0, -109.05]),
    ("America/Los_Angeles", [32.5, -125.0, 49.0, -114.05]),
    ("America/Denver", [31.3, -114.05, 49.0, -102.05]),
    // Alabama, then the Central plains.
    ("America/Chicago", [30.1, -88.5, 35.0, -85.0]),
    ("America/Chicago", [25.8, -104.0, 49.4, -87.5]),
    // The US east south of Lake Ontario, and New England.
    ("America/New_York", [24.5, -87.5, 43.6, -66.9]),
    ("America/New_York", [43.6, -73.4, 47.5, -66.9]),
    ("America/Vancouver", [49.0, -139.1, 60.0, -120.0]),
    ("America/Edmonton", [49.0, -120.0, 60.0, -110.0]),
    ("America/Toronto", [41.6, -95.2, 62.0, -52.0]),
    ("America/Mexico_City", [14.5, -118.0, 32.7, -86.7]),
    // South America.
    ("America/Bogota", [-4.3, -79.1, 12.5, -66.8]),
    ("America/Lima", [-18.4, -81.4, -0.0, -68.6]),
    ("America/Santiago", [-56.0, -76.0, -17.5, -69.5]),
    ("America/Montevideo", [-35.0, -58.1, -30.0, -53.1]),
    ("America/Argentina/Buenos_Aires", [-55.1, -73.6, -21.8, -53.6]),
    ("America/Sao_Paulo", [-34.0, -53.5, 5.3, -34.7]),
    // East and South Asia.
    ("Asia/Macau", [22.1, 113.5, 22.22, 113.6]),
    ("Asia/Hong_Kong", [22.15, 113.8, 22.6, 114.5]),
    ("Asia/Singapore", [1.1, 103.5, 1.5, 104.1]),
    ("Asia/Seoul", [33.0, 124.5, 38.7, 129.6]),
    ("Asia/Tokyo", [24.0, 122.9, 45.6, 146.0]),
    ("Asia/Kuala_Lumpur", [0.8, 99.6, 7.4, 119.3]),
    ("Asia/Makassar", [-11.0, 114.6, 2.0, 125.0]),
    ("Asia/Jakarta", [-11.0, 95.0, 6.0, 114.6]),
    ("Asia/Bangkok", [5.6, 97.3, 20.5, 105.7]),
    ("Asia/Ho_Chi_Minh", [8.4, 102.1, 23.4, 109.5]),
    ("Asia/Shanghai", [18.0, 97.5, 53.6, 134.8]),
    ("Asia/Kolkata", [6.7, 68.1, 35.7, 97.4]),
    // Australia and New Zealand.
    ("Australia/Perth", [-35.2, 112.9, -13.7, 129.0]),
    ("Australia/Darwin", [-26.0, 129.0, -10.9, 138.0]),
    ("Australia/Adelaide", [-38.1, 129.0, -26.0, 141.0]),
    ("Australia/Brisbane", [-29.2, 138.0, -9.1, 153.7]),
    ("Australia/Hobart", [-43.7, 143.8, -39.5, 148.5]),
    ("Australia/Melbourne", [-39.2, 140.9, -34.0, 150.0]),
    ("Australia/Sydney", [-37.6, 141.0, -28.15, 153.7]),
    ("Pacific/Auckland", [-47.5, 166.0, -34.0, 179.0]),
    // The Middle East.
    ("Asia/Bahrain", [25.5, 50.3, 26.4, 50.9]),
    ("Asia/Qatar", [24.4, 50.7, 26.2, 51.7]),
    ("Asia/Dubai", [22.6, 51.5, 26.1, 56.4]),
    ("Asia/Riyadh", [16.3, 34.5, 32.2, 55.7]),
    ("Asia/Baku", [38.4, 44.7, 41.95, 50.6]),
    // Southern Africa.
    ("Africa/Johannesburg", [-35.0, 16.4, -22.1, 33.0]),
];

/// The IANA time zone at (lat, lon) [deg], or UTC where none is known.
pub fn at(lat: f64, lon: f64) -> &'static str {
    BOXES.iter().find(|(_, [s, w, n, e])| (*s..=*n).contains(&lat) && (*w..=*e).contains(&lon)).map_or("UTC", |(name, _)| name)
}

/// Every name [`at`] can give.
pub fn names() -> impl Iterator<Item = &'static str> {
    std::iter::once("UTC").chain(BOXES.iter().map(|(name, _)| *name))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Circuits round the world get their own clocks; every name is one
    /// the sun knows (`apex_render::sun`), with its summer time; a place in
    /// no box, mid-ocean, keeps UTC.
    #[test]
    fn circuits_get_their_clocks() {
        let circuits: &[(&str, f64, f64, &str)] = &[
            ("Silverstone", 52.07, -1.02, "Europe/London"),
            ("Mondello Park", 53.26, -6.75, "Europe/Dublin"),
            ("Portimao", 37.23, -8.63, "Europe/Lisbon"),
            ("Estoril", 38.75, -9.39, "Europe/Lisbon"),
            ("Barcelona-Catalunya", 41.57, 2.26, "Europe/Madrid"),
            ("Jerez", 36.71, -6.03, "Europe/Madrid"),
            ("Navarra", 42.56, -2.17, "Europe/Madrid"),
            ("Pau-Arnos", 43.45, -0.53, "Europe/Paris"),
            ("Paul Ricard", 43.25, 5.79, "Europe/Paris"),
            ("Magny-Cours", 46.86, 3.16, "Europe/Paris"),
            ("Monaco", 43.73, 7.42, "Europe/Monaco"),
            ("Spa-Francorchamps", 50.44, 5.97, "Europe/Brussels"),
            ("Zandvoort", 52.39, 4.54, "Europe/Amsterdam"),
            ("Nurburgring", 50.33, 6.94, "Europe/Berlin"),
            ("Hockenheim", 49.33, 8.57, "Europe/Berlin"),
            ("Sachsenring", 50.79, 12.69, "Europe/Berlin"),
            ("Monza", 45.62, 9.28, "Europe/Rome"),
            ("Imola", 44.34, 11.71, "Europe/Rome"),
            ("Red Bull Ring", 47.22, 14.76, "Europe/Vienna"),
            ("Brno", 49.20, 16.45, "Europe/Prague"),
            ("Most", 50.52, 13.60, "Europe/Prague"),
            ("Slovakia Ring", 48.05, 17.57, "Europe/Bratislava"),
            ("Hungaroring", 47.58, 19.25, "Europe/Budapest"),
            ("Poznan", 52.42, 16.81, "Europe/Warsaw"),
            ("Anderstorp", 57.26, 13.60, "Europe/Stockholm"),
            ("Rudskogen", 59.37, 11.26, "Europe/Oslo"),
            ("Kymi Ring", 60.88, 26.53, "Europe/Helsinki"),
            ("Istanbul Park", 40.95, 29.41, "Europe/Istanbul"),
            ("Sochi", 43.41, 39.96, "Europe/Moscow"),
            ("Watkins Glen", 42.34, -76.93, "America/New_York"),
            ("Daytona", 29.19, -81.07, "America/New_York"),
            ("Indianapolis", 39.79, -86.23, "America/New_York"),
            ("Mosport", 44.05, -78.68, "America/Toronto"),
            ("Gilles Villeneuve", 45.50, -73.52, "America/Toronto"),
            ("Circuit of the Americas", 30.13, -97.64, "America/Chicago"),
            ("Road America", 43.80, -87.99, "America/Chicago"),
            ("Barber", 33.53, -86.62, "America/Chicago"),
            ("Utah Motorsports Campus", 40.58, -112.38, "America/Denver"),
            ("Phoenix Raceway", 33.37, -112.31, "America/Phoenix"),
            ("Laguna Seca", 36.58, -121.75, "America/Los_Angeles"),
            ("Las Vegas", 36.27, -115.01, "America/Los_Angeles"),
            ("Hermanos Rodriguez", 19.40, -99.09, "America/Mexico_City"),
            ("Interlagos", -23.70, -46.70, "America/Sao_Paulo"),
            ("Termas de Rio Hondo", -27.50, -64.86, "America/Argentina/Buenos_Aires"),
            ("Buenos Aires", -34.69, -58.46, "America/Argentina/Buenos_Aires"),
            ("Suzuka", 34.84, 136.54, "Asia/Tokyo"),
            ("Fuji", 35.37, 138.93, "Asia/Tokyo"),
            ("Korea International", 34.73, 126.42, "Asia/Seoul"),
            ("Shanghai International", 31.34, 121.22, "Asia/Shanghai"),
            ("Guia", 22.20, 113.55, "Asia/Macau"),
            ("Marina Bay", 1.29, 103.86, "Asia/Singapore"),
            ("Sepang", 2.76, 101.74, "Asia/Kuala_Lumpur"),
            ("Mandalika", -8.90, 116.30, "Asia/Makassar"),
            ("Buriram", 14.96, 103.08, "Asia/Bangkok"),
            ("Buddh", 28.35, 77.53, "Asia/Kolkata"),
            ("Albert Park", -37.85, 144.97, "Australia/Melbourne"),
            ("Phillip Island", -38.50, 145.23, "Australia/Melbourne"),
            ("Mount Panorama", -33.45, 149.56, "Australia/Sydney"),
            ("The Bend", -35.27, 139.43, "Australia/Adelaide"),
            ("Queensland Raceway", -27.69, 152.65, "Australia/Brisbane"),
            ("Hidden Valley", -12.45, 130.91, "Australia/Darwin"),
            ("Wanneroo", -31.66, 115.79, "Australia/Perth"),
            ("Symmons Plains", -41.65, 147.25, "Australia/Hobart"),
            ("Hampton Downs", -37.36, 175.07, "Pacific/Auckland"),
            ("Sakhir", 26.03, 50.51, "Asia/Bahrain"),
            ("Lusail", 25.49, 51.45, "Asia/Qatar"),
            ("Jeddah Corniche", 21.63, 39.10, "Asia/Riyadh"),
            ("Yas Marina", 24.47, 54.60, "Asia/Dubai"),
            ("Baku", 40.37, 49.85, "Asia/Baku"),
            ("Kyalami", -25.99, 28.07, "Africa/Johannesburg"),
            ("mid-Atlantic", 30.0, -40.0, "UTC"),
        ];
        for &(circuit, lat, lon, want) in circuits {
            assert_eq!(at(lat, lon), want, "{circuit}");
        }
        for name in names() {
            assert!(apex_render::sun::TimeZone::from_name(name).is_ok(), "{name}: not in apex_render::sun::ZONES");
        }
    }
}
