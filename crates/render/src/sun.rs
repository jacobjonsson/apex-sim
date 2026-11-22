use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DateTime {
    pub year: i32,
    pub month: u32,
    pub day: u32,
    pub minute: u32,
}

impl DateTime {
    pub fn parse(date: &str, time: &str, default_year: i32) -> Result<Self, String> {
        let parts: Vec<&str> = date.trim().split('-').collect();
        let number = |s: &str, what: &str| s.parse::<i64>().map_err(|_| format!("{what} in date {date:?}: expected YYYY-MM-DD or MM-DD"));
        let (year, month, day) = match parts.as_slice() {
            [y, m, d] => (number(y, "year")? as i32, number(m, "month")?, number(d, "day")?),
            [m, d] => (default_year, number(m, "month")?, number(d, "day")?),
            _ => return Err(format!("date {date:?}: expected YYYY-MM-DD or MM-DD")),
        };
        if !(1..=12).contains(&month) || day < 1 || day > i64::from(days_in_month(year, month as u32)) {
            return Err(format!("date {date:?}: no such day"));
        }
        let (h, m) = time.trim().split_once(':').ok_or_else(|| format!("time {time:?}: expected HH:MM"))?;
        let (h, m) = (h.parse::<u32>().map_err(|_| format!("time {time:?}: expected HH:MM"))?, m.parse::<u32>().map_err(|_| format!("time {time:?}: expected HH:MM"))?);
        if h > 23 || m > 59 {
            return Err(format!("time {time:?}: no such time"));
        }
        Ok(Self { year, month: month as u32, day: day as u32, minute: h * 60 + m })
    }

    fn days(&self) -> i64 {
        days_from_civil(self.year, self.month, self.day)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Dst {
    None,
    Eu,
    NorthAmerica,
    AustraliaSouth,
    NewZealand,
    Chile,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TimeZone {
    pub name: &'static str,
    pub standard: i32,
    pub dst: Dst,
}

const fn zone(name: &'static str, standard: i32, dst: Dst) -> TimeZone {
    TimeZone { name, standard, dst }
}

pub const UTC: TimeZone = zone("UTC", 0, Dst::None);

pub const ZONES: &[TimeZone] = &[
    UTC,
    zone("Etc/UTC", 0, Dst::None),
    zone("Europe/London", 0, Dst::Eu),
    zone("Europe/Dublin", 0, Dst::Eu),
    zone("Europe/Lisbon", 0, Dst::Eu),
    zone("Europe/Madrid", 60, Dst::Eu),
    zone("Europe/Paris", 60, Dst::Eu),
    zone("Europe/Monaco", 60, Dst::Eu),
    zone("Europe/Brussels", 60, Dst::Eu),
    zone("Europe/Amsterdam", 60, Dst::Eu),
    zone("Europe/Luxembourg", 60, Dst::Eu),
    zone("Europe/Berlin", 60, Dst::Eu),
    zone("Europe/Zurich", 60, Dst::Eu),
    zone("Europe/Rome", 60, Dst::Eu),
    zone("Europe/Vienna", 60, Dst::Eu),
    zone("Europe/Prague", 60, Dst::Eu),
    zone("Europe/Bratislava", 60, Dst::Eu),
    zone("Europe/Budapest", 60, Dst::Eu),
    zone("Europe/Warsaw", 60, Dst::Eu),
    zone("Europe/Copenhagen", 60, Dst::Eu),
    zone("Europe/Oslo", 60, Dst::Eu),
    zone("Europe/Stockholm", 60, Dst::Eu),
    zone("Europe/Helsinki", 120, Dst::Eu),
    zone("Europe/Riga", 120, Dst::Eu),
    zone("Europe/Athens", 120, Dst::Eu),
    zone("Europe/Bucharest", 120, Dst::Eu),
    zone("Europe/Kyiv", 120, Dst::Eu),
    zone("Europe/Istanbul", 180, Dst::None),
    zone("Europe/Moscow", 180, Dst::None),
    zone("America/New_York", -300, Dst::NorthAmerica),
    zone("America/Toronto", -300, Dst::NorthAmerica),
    zone("America/Chicago", -360, Dst::NorthAmerica),
    zone("America/Denver", -420, Dst::NorthAmerica),
    zone("America/Edmonton", -420, Dst::NorthAmerica),
    zone("America/Phoenix", -420, Dst::None),
    zone("America/Los_Angeles", -480, Dst::NorthAmerica),
    zone("America/Vancouver", -480, Dst::NorthAmerica),
    zone("America/Mexico_City", -360, Dst::None),
    zone("America/Bogota", -300, Dst::None),
    zone("America/Lima", -300, Dst::None),
    zone("America/Sao_Paulo", -180, Dst::None),
    zone("America/Argentina/Buenos_Aires", -180, Dst::None),
    zone("America/Montevideo", -180, Dst::None),
    zone("America/Santiago", -240, Dst::Chile),
    zone("Asia/Tokyo", 540, Dst::None),
    zone("Asia/Seoul", 540, Dst::None),
    zone("Asia/Shanghai", 480, Dst::None),
    zone("Asia/Hong_Kong", 480, Dst::None),
    zone("Asia/Macau", 480, Dst::None),
    zone("Asia/Singapore", 480, Dst::None),
    zone("Asia/Kuala_Lumpur", 480, Dst::None),
    zone("Asia/Makassar", 480, Dst::None),
    zone("Asia/Jakarta", 420, Dst::None),
    zone("Asia/Bangkok", 420, Dst::None),
    zone("Asia/Ho_Chi_Minh", 420, Dst::None),
    zone("Asia/Kolkata", 330, Dst::None),
    zone("Australia/Melbourne", 600, Dst::AustraliaSouth),
    zone("Australia/Sydney", 600, Dst::AustraliaSouth),
    zone("Australia/Hobart", 600, Dst::AustraliaSouth),
    zone("Australia/Adelaide", 570, Dst::AustraliaSouth),
    zone("Australia/Brisbane", 600, Dst::None),
    zone("Australia/Darwin", 570, Dst::None),
    zone("Australia/Perth", 480, Dst::None),
    zone("Pacific/Auckland", 720, Dst::NewZealand),
    zone("Asia/Bahrain", 180, Dst::None),
    zone("Asia/Qatar", 180, Dst::None),
    zone("Asia/Riyadh", 180, Dst::None),
    zone("Asia/Dubai", 240, Dst::None),
    zone("Asia/Baku", 240, Dst::None),
    zone("Africa/Johannesburg", 120, Dst::None),
];

impl TimeZone {
    pub fn from_name(name: &str) -> Result<Self, String> {
        ZONES.iter().find(|z| z.name == name).copied().ok_or_else(|| format!("time zone {name:?}: not one of the {} known (apex_render::sun::ZONES)", ZONES.len()))
    }

    pub fn offset_minutes(&self, t: &DateTime) -> i64 {
        let standard = i64::from(self.standard);
        let utc = t.days() * 1440 + i64::from(t.minute) - standard;
        let local = |d: i64, m: i64| d * 1440 + m - standard;
        let at_utc = |d: i64, m: i64| d * 1440 + m;
        let y = t.year;
        let (start, end) = match self.dst {
            Dst::None => return standard,
            Dst::Eu => (at_utc(last_sunday(y, 3), 60), at_utc(last_sunday(y, 10), 60)),
            Dst::NorthAmerica => (local(sunday_on_or_after(y, 3, 8), 120), local(sunday_on_or_after(y, 11, 1), 60)),
            Dst::AustraliaSouth => (local(sunday_on_or_after(y, 10, 1), 120), local(sunday_on_or_after(y, 4, 1), 120)),
            Dst::NewZealand => (local(last_sunday(y, 9), 120), local(sunday_on_or_after(y, 4, 1), 120)),
            Dst::Chile => (at_utc(sunday_on_or_after(y, 9, 2), 240), at_utc(sunday_on_or_after(y, 4, 2), 180)),
        };
        let summer = if start < end {
            utc >= start && utc - 60 < end
        } else {
            utc >= start || utc - 60 < end
        };
        standard + 60 * i64::from(summer)
    }
}

pub fn sun_position(t: &DateTime, zone: TimeZone, lat: f64, lon: f64) -> (f64, f64) {
    let utc_minutes = t.days() as f64 * 1440.0 + f64::from(t.minute) - zone.offset_minutes(t) as f64;
    let n = utc_minutes / 1440.0 + 2_440_587.5 - 2_451_545.0;
    let deg = |x: f64| x.to_radians();
    let l = deg((280.460 + 0.985_647_4 * n).rem_euclid(360.0));
    let g = deg((357.528 + 0.985_600_3 * n).rem_euclid(360.0));
    let lambda = l + deg(1.915) * g.sin() + deg(0.020) * (2.0 * g).sin();
    let epsilon = deg(23.439 - 0.000_000_4 * n);
    let ra = (epsilon.cos() * lambda.sin()).atan2(lambda.cos());
    let dec = (epsilon.sin() * lambda.sin()).asin();
    let gmst_hours = (18.697_374_558 + 24.065_709_824_419_08 * n).rem_euclid(24.0);
    let hour_angle = deg(gmst_hours * 15.0 + lon) - ra;
    let phi = deg(lat);
    let elevation = (phi.sin() * dec.sin() + phi.cos() * dec.cos() * hour_angle.cos()).clamp(-1.0, 1.0).asin();
    let bearing = (-hour_angle.sin()).atan2(dec.tan() * phi.cos() - phi.sin() * hour_angle.cos()).rem_euclid(2.0 * PI);
    (elevation + refraction(elevation), bearing)
}

fn refraction(e: f64) -> f64 {
    let d = e.to_degrees();
    if d < -1.0 {
        return 0.0;
    }
    let arcmin = 1.02 / (d + 10.3 / (d + 5.11)).to_radians().tan();
    (arcmin / 60.0).to_radians()
}

fn is_leap(y: i32) -> bool {
    (y % 4 == 0 && y % 100 != 0) || y % 400 == 0
}

fn days_in_month(y: i32, m: u32) -> u32 {
    match m {
        2 if is_leap(y) => 29,
        2 => 28,
        4 | 6 | 9 | 11 => 30,
        _ => 31,
    }
}

fn days_from_civil(y: i32, m: u32, d: u32) -> i64 {
    let y = i64::from(y) - i64::from(m <= 2);
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = (i64::from(m) + 9) % 12;
    let doy = (153 * mp + 2) / 5 + i64::from(d) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

fn weekday(days: i64) -> i64 {
    (days + 4).rem_euclid(7)
}

fn last_sunday(y: i32, m: u32) -> i64 {
    let last = days_from_civil(y, m, days_in_month(y, m));
    last - weekday(last)
}

fn sunday_on_or_after(y: i32, m: u32, d: u32) -> i64 {
    let day = days_from_civil(y, m, d);
    day + (7 - weekday(day)) % 7
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(date: &str, time: &str) -> DateTime {
        DateTime::parse(date, time, 2026).unwrap()
    }

    #[test]
    fn dates_and_times_parse_and_check() {
        assert_eq!(at("06-20", "14:05"), DateTime { year: 2026, month: 6, day: 20, minute: 845 });
        assert_eq!(at("2024-02-29", "00:00").day, 29);
        assert!(DateTime::parse("2025-02-29", "12:00", 2026).is_err());
        assert!(DateTime::parse("13-01", "12:00", 2026).is_err());
        assert!(DateTime::parse("06-20", "24:00", 2026).is_err());
        assert!(DateTime::parse("June", "12:00", 2026).is_err());
        assert_eq!(days_from_civil(1970, 1, 1), 0);
        assert_eq!(days_from_civil(2000, 3, 1), 11_017);
    }

    fn tz(name: &str) -> TimeZone {
        TimeZone::from_name(name).unwrap()
    }

    #[test]
    fn british_summer_time_starts_and_ends_on_the_last_sundays() {
        assert_eq!(last_sunday(2026, 3), days_from_civil(2026, 3, 29));
        assert_eq!(last_sunday(2026, 10), days_from_civil(2026, 10, 25));
        let uk = tz("Europe/London");
        assert_eq!(uk.offset_minutes(&at("2026-03-29", "00:30")), 0);
        assert_eq!(uk.offset_minutes(&at("2026-03-29", "03:00")), 60);
        assert_eq!(uk.offset_minutes(&at("2026-06-20", "14:00")), 60);
        assert_eq!(uk.offset_minutes(&at("2026-10-25", "00:30")), 60);
        assert_eq!(uk.offset_minutes(&at("2026-10-25", "03:00")), 0);
        assert_eq!(uk.offset_minutes(&at("2026-12-01", "12:00")), 0);
        assert_eq!(UTC.offset_minutes(&at("2026-06-20", "14:00")), 0);
        assert_eq!((uk.name, uk.standard, uk.dst), ("Europe/London", 0, Dst::Eu));
        assert!(TimeZone::from_name("Europe/Atlantis").is_err());
        for name in ["Europe/Rome", "Europe/Brussels", "Europe/Amsterdam", "Europe/Paris", "Europe/Berlin"] {
            let it = tz(name);
            assert_eq!((it.standard, it.dst), (60, Dst::Eu), "{name}");
            assert_eq!(it.offset_minutes(&at("2026-03-29", "01:30")), 60);
            assert_eq!(it.offset_minutes(&at("2026-03-29", "04:00")), 120);
            assert_eq!(it.offset_minutes(&at("2026-09-06", "15:00")), 120);
            assert_eq!(it.offset_minutes(&at("2026-10-25", "01:30")), 120);
            assert_eq!(it.offset_minutes(&at("2026-10-25", "04:00")), 60);
            assert_eq!(it.offset_minutes(&at("2026-12-01", "12:00")), 60);
        }
        let fi = tz("Europe/Helsinki");
        assert_eq!((fi.offset_minutes(&at("2026-03-29", "02:30")), fi.offset_minutes(&at("2026-03-29", "04:30"))), (120, 180));
    }

    #[test]
    fn summer_times_change_on_their_days() {
        assert_eq!(sunday_on_or_after(2026, 3, 8), days_from_civil(2026, 3, 8));
        assert_eq!(sunday_on_or_after(2026, 11, 1), days_from_civil(2026, 11, 1));
        assert_eq!(sunday_on_or_after(2026, 4, 1), days_from_civil(2026, 4, 5));
        assert_eq!(sunday_on_or_after(2026, 9, 2), days_from_civil(2026, 9, 6));
        assert_eq!(last_sunday(2026, 9), days_from_civil(2026, 9, 27));
        let cases: [(&str, &str, &str, i64); 26] = [
            ("America/New_York", "2026-03-08", "01:30", -300),
            ("America/New_York", "2026-03-08", "03:30", -240),
            ("America/New_York", "2026-11-01", "00:30", -240),
            ("America/New_York", "2026-11-01", "02:30", -300),
            ("America/Los_Angeles", "2026-03-08", "01:59", -480),
            ("America/Los_Angeles", "2026-03-08", "03:00", -420),
            ("America/Chicago", "2026-07-04", "12:00", -300),
            ("America/Toronto", "2026-01-15", "12:00", -300),
            ("America/Phoenix", "2026-07-04", "12:00", -420),
            ("Australia/Melbourne", "2026-04-05", "01:30", 660),
            ("Australia/Melbourne", "2026-04-05", "03:30", 600),
            ("Australia/Melbourne", "2026-10-04", "01:30", 600),
            ("Australia/Melbourne", "2026-10-04", "03:30", 660),
            ("Australia/Adelaide", "2026-01-15", "12:00", 630),
            ("Australia/Adelaide", "2026-07-15", "12:00", 570),
            ("Australia/Brisbane", "2026-01-15", "12:00", 600),
            ("Pacific/Auckland", "2026-04-05", "01:30", 780),
            ("Pacific/Auckland", "2026-04-05", "03:30", 720),
            ("Pacific/Auckland", "2026-09-27", "01:30", 720),
            ("Pacific/Auckland", "2026-09-27", "03:30", 780),
            ("America/Santiago", "2026-04-04", "22:30", -180),
            ("America/Santiago", "2026-04-05", "01:00", -240),
            ("America/Santiago", "2026-09-05", "23:30", -240),
            ("America/Santiago", "2026-09-06", "01:30", -180),
            ("Asia/Tokyo", "2026-07-15", "12:00", 540),
            ("Asia/Kolkata", "2026-01-15", "12:00", 330),
        ];
        for (name, date, time, want) in cases {
            assert_eq!(tz(name).offset_minutes(&at(date, time)), want, "{name} {date} {time}");
        }
    }

    #[test]
    fn every_zone_puts_noon_where_the_sun_is() {
        let places: &[(&str, &str, f64, f64, i64, i64)] = &[
            ("UTC", "Greenwich", 51.48, 0.0, 0, 0),
            ("Etc/UTC", "Greenwich", 51.48, 0.0, 0, 0),
            ("Europe/London", "Silverstone", 52.07, -1.02, 0, 60),
            ("Europe/Dublin", "Mondello Park", 53.26, -6.75, 0, 60),
            ("Europe/Lisbon", "Portimao", 37.23, -8.63, 0, 60),
            ("Europe/Madrid", "Barcelona-Catalunya", 41.57, 2.26, 60, 120),
            ("Europe/Paris", "Magny-Cours", 46.86, 3.16, 60, 120),
            ("Europe/Monaco", "Monaco", 43.73, 7.42, 60, 120),
            ("Europe/Brussels", "Spa-Francorchamps", 50.44, 5.97, 60, 120),
            ("Europe/Amsterdam", "Zandvoort", 52.39, 4.54, 60, 120),
            ("Europe/Luxembourg", "Luxembourg", 49.61, 6.13, 60, 120),
            ("Europe/Berlin", "Hockenheim", 49.33, 8.57, 60, 120),
            ("Europe/Zurich", "Zurich", 47.37, 8.54, 60, 120),
            ("Europe/Rome", "Monza", 45.62, 9.28, 60, 120),
            ("Europe/Vienna", "Red Bull Ring", 47.22, 14.76, 60, 120),
            ("Europe/Prague", "Brno", 49.20, 16.45, 60, 120),
            ("Europe/Bratislava", "Slovakia Ring", 48.05, 17.57, 60, 120),
            ("Europe/Budapest", "Hungaroring", 47.58, 19.25, 60, 120),
            ("Europe/Warsaw", "Poznan", 52.42, 16.81, 60, 120),
            ("Europe/Copenhagen", "Jyllandsringen", 56.18, 9.66, 60, 120),
            ("Europe/Oslo", "Rudskogen", 59.37, 11.26, 60, 120),
            ("Europe/Stockholm", "Anderstorp", 57.26, 13.60, 60, 120),
            ("Europe/Helsinki", "Kymi Ring", 60.88, 26.53, 120, 180),
            ("Europe/Riga", "Bikernieki", 56.96, 24.21, 120, 180),
            ("Europe/Athens", "Athens", 37.98, 23.73, 120, 180),
            ("Europe/Bucharest", "Bucharest", 44.43, 26.10, 120, 180),
            ("Europe/Kyiv", "Kyiv", 50.45, 30.52, 120, 180),
            ("Europe/Istanbul", "Istanbul Park", 40.95, 29.41, 180, 180),
            ("Europe/Moscow", "Sochi", 43.41, 39.96, 180, 180),
            ("America/New_York", "Watkins Glen", 42.34, -76.93, -300, -240),
            ("America/Toronto", "Mosport", 44.05, -78.68, -300, -240),
            ("America/Chicago", "Circuit of the Americas", 30.13, -97.64, -360, -300),
            ("America/Denver", "Utah Motorsports Campus", 40.58, -112.38, -420, -360),
            ("America/Edmonton", "Edmonton", 53.55, -113.49, -420, -360),
            ("America/Phoenix", "Phoenix Raceway", 33.37, -112.31, -420, -420),
            ("America/Los_Angeles", "Laguna Seca", 36.58, -121.75, -480, -420),
            ("America/Vancouver", "Vancouver", 49.28, -123.12, -480, -420),
            ("America/Mexico_City", "Hermanos Rodriguez", 19.40, -99.09, -360, -360),
            ("America/Bogota", "Bogota", 4.71, -74.07, -300, -300),
            ("America/Lima", "Lima", -12.05, -77.04, -300, -300),
            ("America/Sao_Paulo", "Interlagos", -23.70, -46.70, -180, -180),
            ("America/Argentina/Buenos_Aires", "Termas de Rio Hondo", -27.50, -64.86, -180, -180),
            ("America/Montevideo", "El Pinar", -34.79, -55.88, -180, -180),
            ("America/Santiago", "Santiago", -33.45, -70.67, -180, -240),
            ("Asia/Tokyo", "Suzuka", 34.84, 136.54, 540, 540),
            ("Asia/Seoul", "Korea International", 34.73, 126.42, 540, 540),
            ("Asia/Shanghai", "Shanghai International", 31.34, 121.22, 480, 480),
            ("Asia/Hong_Kong", "Hong Kong", 22.28, 114.17, 480, 480),
            ("Asia/Macau", "Guia", 22.20, 113.55, 480, 480),
            ("Asia/Singapore", "Marina Bay", 1.29, 103.86, 480, 480),
            ("Asia/Kuala_Lumpur", "Sepang", 2.76, 101.74, 480, 480),
            ("Asia/Makassar", "Mandalika", -8.90, 116.30, 480, 480),
            ("Asia/Jakarta", "Sentul", -6.54, 106.85, 420, 420),
            ("Asia/Bangkok", "Buriram", 14.96, 103.08, 420, 420),
            ("Asia/Ho_Chi_Minh", "Hanoi", 21.01, 105.81, 420, 420),
            ("Asia/Kolkata", "Buddh", 28.35, 77.53, 330, 330),
            ("Australia/Melbourne", "Albert Park", -37.85, 144.97, 660, 600),
            ("Australia/Sydney", "Mount Panorama", -33.45, 149.56, 660, 600),
            ("Australia/Hobart", "Symmons Plains", -41.65, 147.25, 660, 600),
            ("Australia/Adelaide", "The Bend", -35.27, 139.43, 630, 570),
            ("Australia/Brisbane", "Queensland Raceway", -27.69, 152.65, 600, 600),
            ("Australia/Darwin", "Hidden Valley", -12.45, 130.91, 570, 570),
            ("Australia/Perth", "Wanneroo", -31.66, 115.79, 480, 480),
            ("Pacific/Auckland", "Hampton Downs", -37.36, 175.07, 780, 720),
            ("Asia/Bahrain", "Sakhir", 26.03, 50.51, 180, 180),
            ("Asia/Qatar", "Lusail", 25.49, 51.45, 180, 180),
            ("Asia/Riyadh", "Jeddah Corniche", 21.63, 39.10, 180, 180),
            ("Asia/Dubai", "Yas Marina", 24.47, 54.60, 240, 240),
            ("Asia/Baku", "Baku", 40.37, 49.85, 240, 240),
            ("Africa/Johannesburg", "Kyalami", -25.99, 28.07, 120, 120),
        ];
        for z in ZONES {
            assert!(places.iter().any(|p| p.0 == z.name), "{}: no circuit to check it at", z.name);
        }
        for &(name, place, lat, lon, january, july) in places {
            let zone = tz(name);
            for (date, offset, eot) in [("2026-01-15", january, -9.2), ("2026-07-15", july, -6.0)] {
                assert_eq!(zone.offset_minutes(&at(date, "12:00")), offset, "{name} ({place}) {date}");
                let (e, m) = noon(date, zone, lat, lon);
                let want = 720.0 + offset as f64 - 4.0 * lon - eot;
                assert!((f64::from(m) - want).abs() <= 3.0, "{name} ({place}) {date}: noon at {}:{:02}, not {want:.0} min", m / 60, m % 60);
                if e.to_degrees() < 86.0 {
                    let b = sun_position(&DateTime { minute: m, ..at(date, "00:00") }, zone, lat, lon).1.to_degrees();
                    let south = (b - 180.0).abs() < 10.0;
                    let north = b < 10.0 || b > 350.0;
                    let sun_lat = if date.ends_with("01-15") { -21.2 } else { 21.5 };
                    assert!(if lat > sun_lat { south } else { north }, "{name} ({place}) {date}: the noon sun at bearing {b:.1}");
                }
            }
        }
    }
    fn noon(date: &str, zone: TimeZone, lat: f64, lon: f64) -> (f64, u32) {
        (0..24 * 60)
            .map(|m| {
                let t = DateTime { minute: m, ..at(date, "00:00") };
                (sun_position(&t, zone, lat, lon).0, m)
            })
            .fold((f64::MIN, 0), |a, b| if b.0 > a.0 { b } else { a })
    }

    #[test]
    fn noon_heights_follow_the_seasons() {
        let (lat, lon) = (51.5074, -0.1278);
        let uk = tz("Europe/London");
        for (date, height, minute) in [("2026-06-21", 61.94, 13 * 60 + 2), ("2026-12-21", 15.11, 11 * 60 + 58), ("2026-03-20", 38.6, 12 * 60 + 8)] {
            let (e, m) = noon(date, uk, lat, lon);
            assert!((e.to_degrees() - height).abs() < 0.2, "{date}: {} deg", e.to_degrees());
            assert!(m.abs_diff(minute) <= 3, "{date}: noon at {}:{:02}", m / 60, m % 60);
        }
    }

    #[test]
    fn the_sun_rises_in_the_east_peaks_south_and_sets_in_the_west() {
        let (lat, lon) = (51.36, 0.26);
        let uk = tz("Europe/London");
        let morning = sun_position(&at("2026-06-20", "08:00"), uk, lat, lon);
        let noon = sun_position(&at("2026-06-20", "13:00"), uk, lat, lon);
        let evening = sun_position(&at("2026-06-20", "19:00"), uk, lat, lon);
        let deg = |b: f64| b.to_degrees();
        assert!((60.0..120.0).contains(&deg(morning.1)), "morning bearing {}", deg(morning.1));
        assert!((170.0..190.0).contains(&deg(noon.1)), "noon bearing {}", deg(noon.1));
        assert!((260.0..300.0).contains(&deg(evening.1)), "evening bearing {}", deg(evening.1));
        assert!(sun_position(&at("2026-06-20", "01:00"), uk, lat, lon).0 < 0.0);
        let set = (19 * 60..23 * 60).find(|&m| sun_position(&DateTime { minute: m, ..at("2026-06-20", "00:00") }, uk, lat, lon).0 < -0.0145).unwrap();
        assert!(set.abs_diff(21 * 60 + 20) <= 6, "sunset {}:{:02}", set / 60, set % 60);
    }

    #[test]
    fn refraction_lifts_the_sun_most_at_the_horizon() {
        assert!((refraction(0.0).to_degrees() - 0.48).abs() < 0.03);
        assert!(refraction(45f64.to_radians()).to_degrees() < 0.02);
        assert_eq!(refraction(-5f64.to_radians()), 0.0);
    }
}
