//! Where the sun is: elevation and bearing from a date, a local time and a
//! place on Earth, for [`crate::sky::SkySettings`].
//!
//! The solar position is the Astronomical Almanac's low-precision formula
//! (mean longitude and anomaly, ecliptic longitude, obliquity, then right
//! ascension and declination against the local sidereal time): good to
//! about 0.01 deg between 1950 and 2050, far finer than anyone sees a
//! shadow. Near the horizon the atmosphere lifts the sun a little;
//! Sæmundsson's refraction formula adds that (half a degree at sunset).
//!
//! Local time goes to UTC by the place's [`TimeZone`].

use std::f64::consts::PI;

/// A calendar date and a time of day.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DateTime {
    pub year: i32,
    pub month: u32,
    pub day: u32,
    /// Minutes since midnight.
    pub minute: u32,
}

impl DateTime {
    /// From `YYYY-MM-DD` or `MM-DD` (then `default_year`) and `HH:MM`.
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

    /// Days since 1970-01-01 (proleptic Gregorian).
    fn days(&self) -> i64 {
        days_from_civil(self.year, self.month, self.day)
    }
}

/// How a place's clocks relate to UTC.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimeZone {
    Utc,
    /// The UK: GMT, and BST (one hour on) from 01:00 UTC on the last
    /// Sunday of March to 01:00 UTC on the last Sunday of October.
    EuropeLondon,
    /// Central Europe (Italy, Belgium, the Netherlands, France): CET, one
    /// hour ahead of UTC, and CEST (two) over the same EU summer time as
    /// the UK's.
    CentralEurope,
}

impl TimeZone {
    /// The IANA name (`Europe/London`, `Europe/Rome`, `Europe/Brussels`,
    /// `Europe/Amsterdam`, `Europe/Paris`, `UTC`).
    pub fn from_name(name: &str) -> Result<Self, String> {
        match name {
            "UTC" | "Etc/UTC" => Ok(Self::Utc),
            "Europe/London" => Ok(Self::EuropeLondon),
            "Europe/Rome" | "Europe/Brussels" | "Europe/Amsterdam" | "Europe/Paris" | "Europe/Berlin" => Ok(Self::CentralEurope),
            _ => Err(format!("time zone {name:?}: only Europe/London, Europe/Rome, Europe/Brussels, Europe/Amsterdam, Europe/Paris, Europe/Berlin and UTC are known")),
        }
    }

    /// Hours the clocks are ahead of UTC at local time `t`.
    pub fn offset_hours(&self, t: &DateTime) -> i64 {
        let standard = match self {
            Self::Utc => return 0,
            Self::EuropeLondon => 0,
            Self::CentralEurope => 1,
        };
        // EU summer time: from 01:00 UTC on the last Sunday of March to
        // 01:00 UTC on the last Sunday of October. In minutes since 1970,
        // UTC, assuming standard time.
        let at = |date: i64| date * 1440 + 60;
        let start = at(last_sunday(t.year, 3));
        let end = at(last_sunday(t.year, 10));
        let utc = t.days() * 1440 + i64::from(t.minute) - 60 * standard;
        // Local times in the hour that does not exist or repeats fall
        // either side; it does not matter for the sun.
        standard + i64::from(utc >= start && utc - 60 < end)
    }
}

/// The sun's elevation above the horizon and its bearing (clockwise from
/// true north) [rad] seen from latitude `lat` and longitude `lon` [deg,
/// east positive] at local time `t` in `zone`, refraction included.
pub fn sun_position(t: &DateTime, zone: TimeZone, lat: f64, lon: f64) -> (f64, f64) {
    let utc_minutes = t.days() as f64 * 1440.0 + f64::from(t.minute) - 60.0 * zone.offset_hours(t) as f64;
    // Days from J2000.0 (2000-01-01 12:00 UTC; 1970-01-01 is JD 2440587.5).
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

/// How much the atmosphere lifts the sun at true elevation `e` [rad]
/// (Sæmundsson 1986, from the true elevation; standard pressure and
/// temperature).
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

/// Days since 1970-01-01 (Howard Hinnant's algorithm).
fn days_from_civil(y: i32, m: u32, d: u32) -> i64 {
    let y = i64::from(y) - i64::from(m <= 2);
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = (i64::from(m) + 9) % 12;
    let doy = (153 * mp + 2) / 5 + i64::from(d) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

/// Days since 1970 of the last Sunday of month `m` of year `y`.
fn last_sunday(y: i32, m: u32) -> i64 {
    let last = days_from_civil(y, m, days_in_month(y, m));
    // 1970-01-01 was a Thursday: weekday 0 = Sunday.
    let weekday = (last + 4).rem_euclid(7);
    last - weekday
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

    #[test]
    fn british_summer_time_starts_and_ends_on_the_last_sundays() {
        // 2026: 29 March and 25 October.
        assert_eq!(last_sunday(2026, 3), days_from_civil(2026, 3, 29));
        assert_eq!(last_sunday(2026, 10), days_from_civil(2026, 10, 25));
        let uk = TimeZone::EuropeLondon;
        assert_eq!(uk.offset_hours(&at("2026-03-29", "00:30")), 0);
        assert_eq!(uk.offset_hours(&at("2026-03-29", "03:00")), 1);
        assert_eq!(uk.offset_hours(&at("2026-06-20", "14:00")), 1);
        assert_eq!(uk.offset_hours(&at("2026-10-25", "00:30")), 1);
        assert_eq!(uk.offset_hours(&at("2026-10-25", "03:00")), 0);
        assert_eq!(uk.offset_hours(&at("2026-12-01", "12:00")), 0);
        assert_eq!(TimeZone::Utc.offset_hours(&at("2026-06-20", "14:00")), 0);
        assert_eq!(TimeZone::from_name("Europe/London"), Ok(TimeZone::EuropeLondon));
        assert!(TimeZone::from_name("Europe/Stockholm").is_err());
        // Italy and Belgium: CET, CEST from 03:00 local on 29 March to
        // 03:00 local (02:00 CET) on 25 October.
        let it = TimeZone::CentralEurope;
        assert_eq!(TimeZone::from_name("Europe/Rome"), Ok(it));
        assert_eq!(TimeZone::from_name("Europe/Brussels"), Ok(it));
        assert_eq!(TimeZone::from_name("Europe/Amsterdam"), Ok(it));
        assert_eq!(TimeZone::from_name("Europe/Paris"), Ok(it));
        assert_eq!(TimeZone::from_name("Europe/Berlin"), Ok(it));
        assert_eq!(it.offset_hours(&at("2026-03-29", "01:30")), 1);
        assert_eq!(it.offset_hours(&at("2026-03-29", "04:00")), 2);
        assert_eq!(it.offset_hours(&at("2026-09-06", "15:00")), 2);
        assert_eq!(it.offset_hours(&at("2026-10-25", "01:30")), 2);
        assert_eq!(it.offset_hours(&at("2026-10-25", "04:00")), 1);
        assert_eq!(it.offset_hours(&at("2026-12-01", "12:00")), 1);
    }

    /// The highest the sun gets on a day, and when (local time, minutes).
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
        // London: at the June solstice the sun peaks at 90 - 51.51 + 23.44
        // = 61.93 deg (plus 0.01 of refraction), at about 13:02 BST; in
        // December at 15.05 deg (+0.06) about 11:58 GMT; at the March
        // equinox at 38.49 deg about 12:07 GMT (the equation of time).
        let (lat, lon) = (51.5074, -0.1278);
        let uk = TimeZone::EuropeLondon;
        for (date, height, minute) in [("2026-06-21", 61.94, 13 * 60 + 2), ("2026-12-21", 15.11, 11 * 60 + 58), ("2026-03-20", 38.6, 12 * 60 + 8)] {
            let (e, m) = noon(date, uk, lat, lon);
            assert!((e.to_degrees() - height).abs() < 0.2, "{date}: {} deg", e.to_degrees());
            assert!(m.abs_diff(minute) <= 3, "{date}: noon at {}:{:02}", m / 60, m % 60);
        }
    }

    #[test]
    fn the_sun_rises_in_the_east_peaks_south_and_sets_in_the_west() {
        let (lat, lon) = (51.36, 0.26); // Brands Hatch
        let uk = TimeZone::EuropeLondon;
        let morning = sun_position(&at("2026-06-20", "08:00"), uk, lat, lon);
        let noon = sun_position(&at("2026-06-20", "13:00"), uk, lat, lon);
        let evening = sun_position(&at("2026-06-20", "19:00"), uk, lat, lon);
        let deg = |b: f64| b.to_degrees();
        assert!((60.0..120.0).contains(&deg(morning.1)), "morning bearing {}", deg(morning.1));
        assert!((170.0..190.0).contains(&deg(noon.1)), "noon bearing {}", deg(noon.1));
        assert!((260.0..300.0).contains(&deg(evening.1)), "evening bearing {}", deg(evening.1));
        // At night it is below the horizon.
        assert!(sun_position(&at("2026-06-20", "01:00"), uk, lat, lon).0 < 0.0);
        // Midsummer sunset in Kent is about 21:20 BST.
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
