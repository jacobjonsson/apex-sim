//! The track's entry in the track library (`data/tracks/library.toml`):
//! written by every build whose recipe has a `[library]` table, so the
//! library's length, credits and licence follow the data the track was
//! actually built from.
//!
//! Only that track's `[[track]]` block changes: it is replaced in place, or
//! appended when the id is new. The header comments and every other entry
//! are left as they are. The block's `robot_lap` line is kept: only
//! `drive lap` can measure it (a new entry gets none, and the per-track
//! tests ask for one).

use serde::Deserialize;

/// The recipe's `[library]` table.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Info {
    /// Display name of the venue, e.g. "Brands Hatch".
    pub name: String,
    /// Which layout, e.g. "Indy".
    pub layout: String,
    /// ISO 3166-1 alpha-2 code.
    #[serde(default = "default_country")]
    pub country: String,
    /// Added to the credits, e.g. "start/finish line placed by hand".
    pub note: Option<String>,
}

fn default_country() -> String {
    "GB".into()
}

/// What the build used, for the credits and licence.
#[derive(Debug, Clone, Default)]
pub struct Sources {
    /// Who served the terrain.
    pub terrain: crate::terrain::Source,
    /// Survey years of the LiDAR intensity tiles (empty: not used).
    pub intensity_years: Vec<String>,
    /// The asphalt edges were measured in the aerial photo (APE-316).
    pub photo: bool,
}

/// One library entry, as the build knows it.
#[derive(Debug, Clone, PartialEq)]
pub struct Entry {
    pub id: String,
    pub file: String,
    pub name: String,
    pub layout: String,
    pub length_m: u64,
    pub country: String,
    pub credits: String,
    pub licence: String,
    /// Latitude and longitude of the start/finish line [deg].
    pub location: [f64; 2],
    /// Bearing of true north in the track's frame [deg].
    pub true_north_deg: f64,
    /// The local clocks' time zone (IANA name).
    pub time_zone: &'static str,
}

impl Entry {
    /// `origin`: the track frame's origin (the start/finish line) on the
    /// terrain source's grid [m].
    pub fn new(id: &str, file: &str, info: &Info, length_m: f64, sources: &Sources, origin: (f64, f64)) -> Self {
        let (location, true_north_deg) = sources.terrain.grid().place(origin.0, origin.1);
        let mut credits = sources.terrain.credits();
        let years = &sources.intensity_years;
        if !years.is_empty() {
            credits.push_str(&format!(
                " Asphalt edges: Environment Agency National LIDAR Programme intensity, 1 m, surveyed {} (c) Environment Agency copyright and/or database right {}.",
                list(years, " and "),
                list(years, ", ")
            ));
        }
        if sources.photo {
            credits.push_str(&crate::photo::credits());
        }
        credits.push_str(" Outline: (c) OpenStreetMap contributors. Built by track-import; approximate, not a survey");
        if let Some(note) = &info.note {
            credits.push_str("; ");
            credits.push_str(note);
        }
        credits.push('.');
        let data = if years.is_empty() { "Terrain data" } else { "Terrain and intensity data" };
        let photo = if sources.photo { format!(" Aerial photo: {}.", crate::photo::LICENCE) } else { String::new() };
        Self {
            id: id.into(),
            file: file.into(),
            name: info.name.clone(),
            layout: info.layout.clone(),
            length_m: length_m.round() as u64,
            country: info.country.clone(),
            credits,
            licence: format!("Track file and .height file: Open Database License 1.0 (derived from OpenStreetMap). {data}: {}.{photo}", sources.terrain.licence()),
            location,
            true_north_deg,
            time_zone: sources.terrain.time_zone(),
        }
    }

    /// The `[[track]]` block, with `extra` lines (a kept `robot_lap`) last.
    fn block(&self, extra: &[&str]) -> String {
        let mut b = format!(
            "[[track]]\nid = {}\nfile = {}\nname = {}\nlayout = {}\nlength_m = {}\ncountry = {}\nlocation = [{:.5}, {:.5}]\ntrue_north_deg = {:.2}\ntime_zone = {}\ncredits = {}\nlicence = {}\n",
            quote(&self.id),
            quote(&self.file),
            quote(&self.name),
            quote(&self.layout),
            self.length_m,
            quote(&self.country),
            self.location[0],
            self.location[1],
            self.true_north_deg,
            quote(self.time_zone),
            quote(&self.credits),
            quote(&self.licence)
        );
        for l in extra {
            b.push_str(l);
            b.push('\n');
        }
        b
    }
}

/// Distinct years in order, joined.
fn list(years: &[String], sep: &str) -> String {
    let mut v: Vec<&str> = years.iter().map(String::as_str).collect();
    v.sort_unstable();
    v.dedup();
    v.join(sep)
}

/// A TOML basic string.
fn quote(s: &str) -> String {
    let mut q = String::with_capacity(s.len() + 2);
    q.push('"');
    for c in s.chars() {
        match c {
            '"' => q.push_str("\\\""),
            '\\' => q.push_str("\\\\"),
            '\n' => q.push_str("\\n"),
            c => q.push(c),
        }
    }
    q.push('"');
    q
}

/// What `upsert` did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Change {
    Added,
    Updated,
    Unchanged,
}

/// The library text with `entry`'s block added or replaced; the result is
/// checked by the track crate's own parser.
pub fn upsert(text: &str, entry: &Entry) -> Result<(String, Change), String> {
    // Header, then one chunk per `[[track]]` block (its lines up to the next).
    let lines: Vec<&str> = text.lines().collect();
    let starts: Vec<usize> = lines.iter().enumerate().filter(|(_, l)| l.trim() == "[[track]]").map(|(i, _)| i).collect();
    let header = lines[..starts.first().copied().unwrap_or(lines.len())].join("\n");
    let mut blocks: Vec<String> = starts
        .iter()
        .enumerate()
        .map(|(k, &s)| {
            let e = starts.get(k + 1).copied().unwrap_or(lines.len());
            lines[s..e].join("\n").trim_end().to_string() + "\n"
        })
        .collect();
    let id_line = format!("id = {}", quote(&entry.id));
    let found = blocks.iter().position(|b| b.lines().any(|l| l.trim() == id_line));
    let change = match found {
        Some(k) => {
            let kept: Vec<&str> = blocks[k].lines().filter(|l| l.trim_start().starts_with("robot_lap")).collect();
            let new = entry.block(&kept);
            if new == blocks[k] {
                Change::Unchanged
            } else {
                blocks[k] = new;
                Change::Updated
            }
        }
        None => {
            blocks.push(entry.block(&[]));
            Change::Added
        }
    };
    let mut out = header.trim_end().to_string();
    for b in &blocks {
        out.push_str("\n\n");
        out.push_str(b.trim_end());
    }
    out.push('\n');
    apex_track::TrackLibrary::from_toml_str(&out).map_err(|e| format!("the updated track library would not load: {e}"))?;
    Ok((out, change))
}

#[cfg(test)]
mod tests {
    use super::*;

    const LIB: &str = "# The track library.\n# (header comments)\n\n[[track]]\nid = \"apex_park\"\nfile = \"tracks/apex_park.toml\"\nname = \"Apex Park\"\nlayout = \"Club\"\nlength_m = 1871\ncountry = \"--\"\ncredits = \"Original\"\nlicence = \"Ours\"\nrobot_lap = [57.71, 58.71] # measured 0:58.210\n\n[[track]]\nid = \"brands_hatch_indy\"\nfile = \"tracks/brands_hatch_indy.toml\"\nname = \"Brands Hatch\"\nlayout = \"Indy\"\nlength_m = 1900\ncountry = \"GB\"\ncredits = \"old\"\nlicence = \"old\"\nrobot_lap = [56.87, 57.87] # measured 0:57.373\n";

    /// Brands Hatch's start/finish line on the National Grid.
    const BRANDS: (f64, f64) = (557_450.4, 164_775.6);

    fn info(note: Option<&str>) -> Info {
        Info { name: "Brands Hatch".into(), layout: "Indy".into(), country: "GB".into(), note: note.map(str::to_string) }
    }

    #[test]
    fn credits_follow_the_sources() {
        let plain = Entry::new("x", "tracks/x.toml", &info(None), 1930.6, &Sources::default(), BRANDS);
        assert_eq!(plain.length_m, 1931);
        assert!(plain.credits.starts_with("Terrain: Environment Agency LIDAR Composite DTM 2022"));
        assert!(!plain.credits.contains("intensity") && plain.licence.contains("Terrain data: Open Government Licence"));
        let sources = Sources { intensity_years: vec!["2021".into(), "2018".into(), "2021".into()], ..Sources::default() };
        let both = Entry::new("x", "tracks/x.toml", &info(Some("start/finish line placed by hand")), 1930.0, &sources, BRANDS);
        assert!(both.credits.contains("intensity, 1 m, surveyed 2018 and 2021 (c) Environment Agency copyright and/or database right 2018, 2021."), "{}", both.credits);
        assert!(both.credits.ends_with("not a survey; start/finish line placed by hand."), "{}", both.credits);
        assert!(both.licence.contains("Terrain and intensity data"));
        // Where it is: Brands Hatch, true north 1.8 deg west of grid north.
        assert!((both.location[0] - 51.357).abs() < 0.01 && (both.location[1] - 0.262).abs() < 0.01, "{:?}", both.location);
        assert!((both.true_north_deg + 1.77).abs() < 0.05, "{}", both.true_north_deg);
        assert!(both.block(&[]).contains("\nlocation = [51.36023, 0.26009]\ntrue_north_deg = -1.77\ntime_zone = \"Europe/London\"\n"), "{}", both.block(&[]));
    }

    #[test]
    fn upsert_replaces_one_block_and_keeps_the_rest() {
        let e = Entry::new("brands_hatch_indy", "tracks/brands_hatch_indy.toml", &info(None), 1931.0, &Sources { intensity_years: vec!["2018".into()], ..Sources::default() }, BRANDS);
        let (out, change) = upsert(LIB, &e).unwrap();
        assert_eq!(change, Change::Updated);
        // Header and the other entry untouched; robot_lap and its comment kept.
        assert!(out.starts_with("# The track library.\n# (header comments)\n\n[[track]]\nid = \"apex_park\""));
        assert!(out.contains("robot_lap = [57.71, 58.71] # measured 0:58.210\n\n[[track]]\nid = \"brands_hatch_indy\""));
        assert!(out.contains("length_m = 1931\n") && !out.contains("credits = \"old\""));
        assert!(out.ends_with("robot_lap = [56.87, 57.87] # measured 0:57.373\n"), "{out}");
        // Again: nothing to change.
        let (again, change) = upsert(&out, &e).unwrap();
        assert_eq!((again.as_str(), change), (out.as_str(), Change::Unchanged));
        // A new id is appended, without a robot_lap.
        let new = Entry::new("brands_hatch_gp", "tracks/brands_hatch_gp.toml", &Info { layout: "Grand Prix".into(), ..info(None) }, 3903.0, &Sources::default(), BRANDS);
        let (added, change) = upsert(&out, &new).unwrap();
        assert_eq!(change, Change::Added);
        assert!(added.starts_with(&out) && added.ends_with("Terrain data: Open Government Licence v3.0.\"\n"), "{added}");
        assert_eq!(apex_track::TrackLibrary::from_toml_str(&added).unwrap().tracks.len(), 3);
    }

    #[test]
    fn upsert_refuses_a_broken_result() {
        // The same file as another id: the library parser rejects it.
        let clash = Entry::new("other", "tracks/apex_park.toml", &info(None), 100.0, &Sources::default(), BRANDS);
        assert!(upsert(LIB, &clash).unwrap_err().contains("would not load"));
        assert_eq!(quote("a \"b\" \\ c"), "\"a \\\"b\\\" \\\\ c\"");
    }
}
