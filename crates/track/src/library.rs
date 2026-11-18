//! The track library: `data/tracks/library.toml` names every track the
//! tools can pick by id, with what to show about it (display name, layout,
//! length, country, credits and licence).
//!
//! Every tool's `--track` takes an id (`--track zandvoort`) or, as
//! before the library, a track file relative to `data/`
//! (`--track tracks/zandvoort.toml`): [`TrackLibrary::select`]
//! turns either into a [`Selection`], and [`Track::open`] loads it.

use crate::{Track, TrackError};
use serde::Deserialize;
use std::path::Path;

/// One track in the library.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TrackEntry {
    /// What `--track` takes: lower-case ASCII letters, digits and `_`.
    pub id: String,
    /// Track file, relative to `data/`.
    pub file: String,
    /// Display name.
    pub name: String,
    /// Which layout of the venue.
    pub layout: String,
    /// Lap length as built [m].
    pub length_m: f64,
    /// ISO 3166-1 alpha-2 code, or `--` for an invented track.
    pub country: String,
    /// Latitude and longitude of the start/finish line [deg, WGS84; east
    /// positive]: where the sun is seen from. An invented track gets a
    /// made-up place.
    #[serde(default)]
    pub location: Option<[f64; 2]>,
    /// Bearing of true north in the track's frame, clockwise from its +y
    /// [deg] (the National Grid's north is not quite true north).
    #[serde(default)]
    pub true_north_deg: f64,
    /// The local clocks' time zone (IANA name, e.g. `Europe/London`).
    #[serde(default)]
    pub time_zone: Option<String>,
    /// Where the data comes from.
    pub credits: String,
    /// Licence of the track file and its data files.
    pub licence: String,
    /// Where the robot's flying lap (lap 2 of `drive lap`, default car and
    /// pace, 20 degC) must land: [fastest, slowest] [s]. The per-track
    /// tests in apex-drive require it for every listed track.
    #[serde(default)]
    pub robot_lap: Option<[f64; 2]>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct LibraryFile {
    track: Vec<TrackEntry>,
}

/// All tracks in `data/tracks/library.toml`, in file order; the first is
/// the default.
#[derive(Debug, Clone, PartialEq)]
pub struct TrackLibrary {
    pub tracks: Vec<TrackEntry>,
}

/// Which track a tool was asked for.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Selection {
    /// The library id; None for a file the library does not list.
    pub id: Option<String>,
    /// Track file, relative to `data/`.
    pub file: String,
}

impl TrackLibrary {
    /// Where the library is, relative to `data/`.
    pub const FILE: &'static str = "tracks/library.toml";

    /// Read `data_dir/tracks/library.toml`.
    pub fn load(data_dir: &Path) -> Result<Self, TrackError> {
        let text = std::fs::read_to_string(data_dir.join(Self::FILE)).map_err(TrackError::Io)?;
        Self::from_toml_str(&text)
    }

    /// A library from TOML text; checks the ids and files are unique and
    /// well formed.
    pub fn from_toml_str(text: &str) -> Result<Self, TrackError> {
        let file: LibraryFile = toml::from_str(text).map_err(TrackError::Parse)?;
        let invalid = |m: String| Err(TrackError::Invalid(format!("track library: {m}")));
        if file.track.is_empty() {
            return invalid("no tracks".into());
        }
        for (i, t) in file.track.iter().enumerate() {
            if t.id.is_empty() || !t.id.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_') {
                return invalid(format!("id {:?}: use lower-case letters, digits and _", t.id));
            }
            if !t.file.ends_with(".toml") {
                return invalid(format!("{}: file {:?} is not a .toml file", t.id, t.file));
            }
            if !(t.length_m > 0.0 && t.length_m.is_finite()) {
                return invalid(format!("{}: length_m {} must be > 0", t.id, t.length_m));
            }
            if let Some([lo, hi]) = t.robot_lap
                && !(lo > 0.0 && hi > lo && hi.is_finite())
            {
                return invalid(format!("{}: robot_lap [{lo}, {hi}] must be [fastest, slowest] s, fastest > 0", t.id));
            }
            if let Some(dup) = file.track[..i].iter().find(|o| o.id == t.id || o.file == t.file) {
                return invalid(format!("{} and {} share an id or a file", dup.id, t.id));
            }
        }
        Ok(Self { tracks: file.track })
    }

    /// The default track (the first listed).
    pub fn default_entry(&self) -> &TrackEntry {
        &self.tracks[0]
    }

    /// The track with this id.
    pub fn get(&self, id: &str) -> Option<&TrackEntry> {
        self.tracks.iter().find(|t| t.id == id)
    }

    /// The track whose file (relative to `data/`) this is.
    pub fn by_file(&self, file: &str) -> Option<&TrackEntry> {
        let file = normalise(file);
        self.tracks.iter().find(|t| normalise(&t.file) == file)
    }

    /// `arg` as given to `--track`: an id, or a track file relative to
    /// `data/` (ending `.toml`; given its id when the library lists it).
    pub fn resolve(&self, arg: &str) -> Result<Selection, TrackError> {
        if let Some(t) = self.get(arg) {
            return Ok(Selection { id: Some(t.id.clone()), file: t.file.clone() });
        }
        if is_file(arg) {
            return Ok(Selection { id: self.by_file(arg).map(|t| t.id.clone()), file: arg.to_string() });
        }
        let ids: Vec<&str> = self.tracks.iter().map(|t| t.id.as_str()).collect();
        Err(TrackError::Invalid(format!(
            "unknown track {arg:?}: known ids are {} (or give a track file relative to data/, e.g. tracks/zandvoort.toml)",
            ids.join(", ")
        )))
    }

    /// `arg` (an id or a file, see [`Self::resolve`]) against the library
    /// in `data_dir`, or the default track for None. A file still works
    /// without a library (it then has no id).
    pub fn select(data_dir: &Path, arg: Option<&str>) -> Result<Selection, TrackError> {
        match (Self::load(data_dir), arg) {
            (Ok(lib), Some(a)) => lib.resolve(a),
            (Ok(lib), None) => {
                let t = lib.default_entry();
                Ok(Selection { id: Some(t.id.clone()), file: t.file.clone() })
            }
            (Err(TrackError::Io(e)), Some(a)) if e.kind() == std::io::ErrorKind::NotFound && is_file(a) => {
                Ok(Selection { id: None, file: a.to_string() })
            }
            (Err(e), _) => Err(e),
        }
    }
}

/// An argument that names a track file rather than an id.
fn is_file(arg: &str) -> bool {
    arg.ends_with(".toml")
}

/// Forward slashes, no leading `./`: how two spellings of one file compare.
fn normalise(file: &str) -> String {
    let f = file.replace('\\', "/");
    f.strip_prefix("./").unwrap_or(&f).to_string()
}

impl Track {
    /// Load the track `arg` names (an id or a file, see
    /// [`TrackLibrary::resolve`]; None: the default track) from `data_dir`.
    pub fn open(data_dir: &Path, arg: Option<&str>) -> Result<(Selection, Self), TrackError> {
        let sel = TrackLibrary::select(data_dir, arg)?;
        let track = Self::load(data_dir, &sel.file)?;
        Ok((sel, track))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Material;
    use apex_core::math::Vec3;
    use apex_core::surface::Surface;
    use std::path::PathBuf;

    fn data() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    /// Every listed track loads, its length matches the manifest within
    /// 1 %, its file carries a licence note, and the default is Zandvoort.
    #[test]
    fn the_library_lists_loadable_tracks() {
        let lib = TrackLibrary::load(&data()).expect("library");
        assert_eq!(lib.default_entry().id, "zandvoort");
        for t in &lib.tracks {
            let track = Track::load(&data(), &t.file).unwrap_or_else(|e| panic!("{}: {e}", t.id));
            let err = (track.length() - t.length_m).abs() / t.length_m;
            assert!(err < 0.01, "{}: {:.0} m built, {} m listed", t.id, track.length(), t.length_m);
            assert!(!t.credits.is_empty() && !t.licence.is_empty() && !t.name.is_empty() && !t.layout.is_empty(), "{}", t.id);
        }
        let zandvoort = lib.get("zandvoort").unwrap();
        assert!(zandvoort.licence.contains("Open Database License") && zandvoort.licence.contains("CC0"));
        assert_eq!((zandvoort.country.as_str(), zandvoort.time_zone.as_deref()), ("NL", Some("Europe/Amsterdam")));
    }

    #[test]
    fn ids_and_files_both_select_a_track() {
        let lib = TrackLibrary::load(&data()).unwrap();
        let by_id = lib.resolve("zandvoort").unwrap();
        assert_eq!(by_id, Selection { id: Some("zandvoort".into()), file: "tracks/zandvoort.toml".into() });
        // The old way, a file relative to data/: the id is found too.
        assert_eq!(lib.resolve("tracks/zandvoort.toml").unwrap(), by_id);
        assert_eq!(lib.resolve(".\\tracks\\zandvoort.toml").unwrap().id.as_deref(), Some("zandvoort"));
        // A file the library does not list: no id.
        assert_eq!(lib.resolve("tracks/elsewhere.toml").unwrap(), Selection { id: None, file: "tracks/elsewhere.toml".into() });
        let e = lib.resolve("zand").unwrap_err().to_string();
        assert!(e.contains("zandvoort") && e.contains("tracks/zandvoort.toml"), "{e}");
        assert_eq!(TrackLibrary::select(&data(), None).unwrap().id.as_deref(), Some("zandvoort"));
        let (sel, track) = Track::open(&data(), Some("zandvoort")).unwrap();
        assert_eq!((sel.file.as_str(), track.name()), ("tracks/zandvoort.toml", "Circuit Zandvoort"));
        // No library: files still load, ids do not.
        let nowhere = data().join("no-such-dir");
        assert_eq!(TrackLibrary::select(&nowhere, Some("tracks/a.toml")).unwrap().id, None);
        assert!(TrackLibrary::select(&nowhere, Some("zandvoort")).is_err());
    }

    /// The data digest is stable across loads, differs between tracks, sees
    /// the heightmap and a one-byte change to the track file, and ignores
    /// line endings.
    #[test]
    fn data_digest_follows_the_data() {
        const SQUARE: &str = "name = \"square\"\nwidth = 10.0\npoints = [[0, 0, 0], [100, 0, 0], [200, 0, 0.2], [260, 60, 0], [200, 120, 0], [100, 120, 0], [0, 120, 0], [-60, 60, 0]]\n";
        let z = Track::load(&data(), "tracks/zandvoort.toml").unwrap();
        assert_eq!(z.data_digest(), Track::load(&data(), "tracks/zandvoort.toml").unwrap().data_digest());
        let a = Track::from_toml_str(SQUARE).unwrap();
        assert_eq!(a.data_digest(), Track::from_toml_str(SQUARE).unwrap().data_digest());
        assert_ne!(a.data_digest(), z.data_digest());
        // Line endings do not count: an LF and a CRLF checkout agree.
        let crlf = SQUARE.replace('\n', "\r\n");
        assert_eq!(Track::from_toml_str(&crlf).unwrap().data_digest(), a.data_digest());
        let changed = SQUARE.replace("[200, 0, 0.2]", "[200, 0, 0.3]");
        assert_ne!(Track::from_toml_str(&changed).unwrap().data_digest(), a.data_digest());
        // Zandvoort: more than the TOML text (the heightmap is in it), and
        // its line endings do not count either.
        let text = std::fs::read_to_string(data().join("tracks/zandvoort.toml")).unwrap();
        let mut toml_only = apex_core::digest::Fnv64::new();
        toml_only.bytes(text.replace("\r\n", "\n").as_bytes());
        assert_ne!(toml_only.finish(), z.data_digest());
    }

    #[test]
    fn bad_libraries_are_rejected() {
        let entry = |id: &str, file: &str| {
            format!(
                "[[track]]\nid = \"{id}\"\nfile = \"{file}\"\nname = \"N\"\nlayout = \"L\"\nlength_m = 1000\ncountry = \"--\"\ncredits = \"c\"\nlicence = \"l\"\n"
            )
        };
        assert!(TrackLibrary::from_toml_str(&entry("ok_1", "tracks/a.toml")).is_ok());
        assert!(TrackLibrary::from_toml_str("track = []").is_err());
        assert!(TrackLibrary::from_toml_str(&entry("Bad-Id", "tracks/a.toml")).is_err());
        assert!(TrackLibrary::from_toml_str(&entry("a", "tracks/a.txt")).is_err());
        let dup = format!("{}{}", entry("a", "tracks/a.toml"), entry("a", "tracks/b.toml"));
        assert!(TrackLibrary::from_toml_str(&dup).is_err());
        let dup_file = format!("{}{}", entry("a", "tracks/a.toml"), entry("b", "tracks/a.toml"));
        assert!(TrackLibrary::from_toml_str(&dup_file).is_err());
        let window = |w: &str| TrackLibrary::from_toml_str(&format!("{}robot_lap = {w}\n", entry("a", "tracks/a.toml")));
        assert_eq!(window("[57.5, 58.5]").unwrap().tracks[0].robot_lap, Some([57.5, 58.5]));
        assert!(window("[58.5, 57.5]").is_err());
        assert!(window("[0, 57.5]").is_err());
        assert!(window("[57.5]").is_err());
    }

    /// The per-track checks every library track must pass (APE-62): it
    /// loads, its asphalt never meets another part of the lap, and its
    /// centreline is asphalt (or a painted line) at the centreline's own
    /// height all the way round. The robot lap is checked in apex-drive
    /// (`every_library_track_has_a_valid_robot_lap`).
    #[test]
    fn every_library_track_is_sound() {
        let lib = TrackLibrary::load(&data()).expect("library");
        for t in &lib.tracks {
            let track = Track::load(&data(), &t.file).unwrap_or_else(|e| panic!("{}: does not load: {e}", t.id));
            // Separate parts of the lap keep at least 1 m clear between their
            // kerbs, using each part's own width there. Some circuits run two
            // parts of the lap side by side with only a wall between (Cadwell
            // Park's start straight and the run up to the Mountain: about 2 m
            // between kerbs).
            let (_, wide) = track.edge_offset_range();
            let stations = track.stations();
            let index = |s: f64| (s / track.length() * stations.len() as f64).round() as usize % stations.len();
            // The asphalt and its kerb strip there (the wider side).
            let reach = |s: f64| {
                let strip = track.kerb_strip(index(s));
                stations[index(s)].half_width + strip[0].max(strip[1])
            };
            let overlaps: Vec<_> = track
                .close_approaches(2.0 * (wide + track.widest_kerb_strip()) + 1.0)
                .into_iter()
                .filter(|&(s1, s2, d)| d < reach(s1) + reach(s2) + 1.0)
                .collect();
            assert!(overlaps.is_empty(), "{}: separate parts of the lap closer than 1 m between kerbs at (s1, s2, distance) {overlaps:.0?}", t.id);
            let paint = [Material::Asphalt.properties(), Material::Line.properties()];
            let mut lines = 0;
            for st in track.stations() {
                let c = track.contact(st.centre + Vec3::Z * 0.3);
                assert!(paint.contains(&c.properties), "{}: centreline off the asphalt at s = {:.1} m", t.id, st.s);
                lines += usize::from(c.properties == paint[1]);
                // (The centre's height, and the cross-section profile's there.)
                let z = st.centre.z + st.profile_height(0.0);
                assert!((c.point.z - z).abs() < 0.02, "{}: s = {:.1} m: surface {:.3} m vs centreline {z:.3} m", t.id, st.s, c.point.z);
            }
            // Paint only at the start/finish line, not along the lap.
            assert!(lines * 10 < track.stations().len(), "{}: {lines} centreline stations on paint", t.id);
            assert!(t.robot_lap.is_some(), "{}: add robot_lap = [fastest, slowest] to library.toml", t.id);
            // A 60-car grid (the track's slots): every slot on the asphalt with a car's width
            // clear to either side, behind the line, apart from the others.
            let slots: Vec<_> = (0..60).map(|k| track.grid_slot(k)).collect();
            for (k, &(x, y, yaw)) in slots.iter().enumerate() {
                let side = Vec3::new(-yaw.sin(), yaw.cos(), 0.0) * 1.0;
                for p in [Vec3::new(x, y, 0.0) + side, Vec3::new(x, y, 0.0) - side] {
                    let z = track.stations()[track.locate(p, None).index].centre.z;
                    let c = track.contact(Vec3::new(p.x, p.y, z + 0.3));
                    assert!(paint.contains(&c.properties), "{}: grid slot {k} off the asphalt", t.id);
                }
                for (j, &(x2, y2, _)) in slots[..k].iter().enumerate() {
                    assert!((x - x2).hypot(y - y2) > 4.0, "{}: grid slots {j} and {k} overlap", t.id);
                }
            }
            // Practice starts in the pit lane: a car's footprint on its
            // asphalt, off the lap's asphalt and kerbs, and past the
            // start/finish line where the lane passes it.
            match (track.pit_lane(), track.pit_start()) {
                (None, None) => {}
                (Some(pit), Some((x, y, yaw))) => {
                    let (along, side) = (Vec3::new(yaw.cos(), yaw.sin(), 0.0), Vec3::new(-yaw.sin(), yaw.cos(), 0.0));
                    let near = pit.stations().iter().min_by(|a, b| (a.centre.x - x).hypot(a.centre.y - y).total_cmp(&(b.centre.x - x).hypot(b.centre.y - y))).expect("a lane");
                    assert!(along.dot(near.tangent) > 0.95, "{}: the pit box faces off down the lane", t.id);
                    for (a, s) in [(2.0, 1.0), (2.0, -1.0), (-2.0, 1.0), (-2.0, -1.0)] {
                        let p = Vec3::new(x, y, 0.0) + along * a + side * s;
                        let c = track.contact(Vec3::new(p.x, p.y, near.centre.z + 0.5));
                        assert_eq!(c.properties, paint[0], "{}: pit box corner off the lane's asphalt", t.id);
                        assert!((c.point.z - near.centre.z).abs() < 0.3, "{}: pit box corner at {:.2} m, lane at {:.2} m", t.id, c.point.z, near.centre.z);
                        let at = track.locate(p, None);
                        assert!(at.offset.abs() > track.edge_offset_at(at.index) + track.kerb_strip(at.index)[0].max(track.kerb_strip(at.index)[1]), "{}: pit box on the lap", t.id);
                    }
                    let st = pit.stations();
                    let lap_s = |p: &crate::PitStation| track.stations()[p.lap_index].s;
                    let passes = st.windows(2).any(|w| lap_s(&w[0]) - lap_s(&w[1]) > 0.5 * track.length());
                    let s = track.locate(Vec3::new(x, y, 0.0), None).s;
                    assert!(!passes || s < 0.5 * track.length(), "{}: the pit box at s = {s:.0} m stands before the line", t.id);
                    println!("{}: pit box {:.0} m down the {:.0} m lane, lap s = {s:.0} m", t.id, near.s, pit.length());
                }
                (lane, start) => panic!("{}: pit lane {} but pit start {start:?}", t.id, lane.is_some()),
            }
            println!("{}: {} stations on asphalt ({lines} on the start line), no self-overlap", t.id, track.stations().len());
        }
    }
}
