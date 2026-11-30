use serde::Deserialize;
use std::path::Path;
use super::venue::format_lap;

pub(crate) const TARGETS_DIR: &str = "targets";
pub(crate) const BAND_PACE_SHARE: f64 = 1.0;

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct LapBand {
    pub(crate) track: String,
    pub(crate) lap_s: [f64; 2],
    pub(crate) basis: Basis,
    pub(crate) source: String,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct RobotLap {
    pub(crate) track: String,
    pub(crate) lap_s: [f64; 2],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
pub(crate) enum Basis {
    Reg,
    Pub,
    Est,
    Feel,
}

impl Basis {
    fn label(self) -> &'static str {
        match self {
            Basis::Reg => "reg",
            Basis::Pub => "pub",
            Basis::Est => "est",
            Basis::Feel => "feel",
        }
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct CarTargets {
    pub(crate) car: String,
    #[serde(default)]
    pub(crate) lap: Vec<LapBand>,
    #[serde(default)]
    pub(crate) robot_lap: Vec<RobotLap>,
    #[serde(skip)]
    pub(crate) file: String,
}

impl CarTargets {
    pub(crate) fn from_toml_str(text: &str) -> Result<Self, String> {
        let targets: Self = toml::from_str(text).map_err(|e| e.to_string())?;
        let windows = targets.lap.iter().map(|b| ("lap band", &b.track, b.lap_s)).chain(targets.robot_lap.iter().map(|w| ("robot lap window", &w.track, w.lap_s)));
        for (what, track, [fastest, slowest]) in windows {
            if !(fastest > 0.0 && fastest < slowest && slowest.is_finite()) {
                return Err(format!("{track}: {what} lap_s [{fastest}, {slowest}] must be [fastest, slowest] s, fastest > 0"));
            }
        }
        for band in &targets.lap {
            if targets.lap.iter().filter(|b| b.track == band.track).count() > 1 {
                return Err(format!("{}: more than one lap band", band.track));
            }
        }
        for w in &targets.robot_lap {
            if targets.robot_lap.iter().filter(|o| o.track == w.track).count() > 1 {
                return Err(format!("{}: more than one robot lap window", w.track));
            }
        }
        Ok(targets)
    }

    pub(crate) fn all(data_dir: &Path) -> Result<Vec<Self>, String> {
        let dir = data_dir.join(TARGETS_DIR);
        let Ok(entries) = std::fs::read_dir(&dir) else {
            return Ok(Vec::new());
        };
        let mut paths: Vec<_> = entries.filter_map(|e| e.ok().map(|e| e.path())).filter(|p| p.extension().is_some_and(|x| x == "toml")).collect();
        paths.sort();
        paths
            .iter()
            .map(|p| {
                let text = std::fs::read_to_string(p).map_err(|e| format!("{}: {e}", p.display()))?;
                let shown = format!("data/{TARGETS_DIR}/{}", p.file_name().map_or_else(String::new, |n| n.to_string_lossy().into_owned()));
                Self::from_toml_str(&text).map(|t| Self { file: shown, ..t }).map_err(|e| format!("{}: {e}", p.display()))
            })
            .collect()
    }

    pub(crate) fn for_car(data_dir: &Path, car_file: &str) -> Result<Option<Self>, String> {
        let wanted = car_file.replace('\\', "/");
        let mut found = Self::all(data_dir)?.into_iter().filter(|t| t.car == wanted);
        let first = found.next();
        match found.next() {
            Some(_) => Err(format!("{wanted}: more than one target file in data/{TARGETS_DIR}")),
            None => Ok(first),
        }
    }

    pub(crate) fn lap_band(&self, track_id: &str) -> Option<&LapBand> {
        self.lap.iter().find(|b| b.track == track_id)
    }

    pub(crate) fn robot_lap(&self, track_id: &str) -> Option<[f64; 2]> {
        self.robot_lap.iter().find(|w| w.track == track_id).map(|w| w.lap_s)
    }

    pub(crate) fn robot_lap_of(data_dir: &Path, car_file: &str, track_id: &str) -> Option<[f64; 2]> {
        Self::for_car(data_dir, car_file).ok()??.robot_lap(track_id)
    }
}

impl LapBand {
    pub(crate) fn contains(&self, lap_s: f64) -> bool {
        (self.lap_s[0]..=self.lap_s[1]).contains(&lap_s)
    }

    pub(crate) fn text(&self) -> String {
        format!("{} .. {} [{}]", format_lap(self.lap_s[0]), format_lap(self.lap_s[1]), self.basis.label())
    }

    pub(crate) fn verdict(&self, best_s: f64) -> String {
        let [fastest, slowest] = self.lap_s;
        if self.contains(best_s) {
            "inside it".into()
        } else if best_s < fastest {
            format!("{:.3} s under it", fastest - best_s)
        } else {
            format!("{:.3} s over it", best_s - slowest)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ONE: &str = "car = \"cars/a.toml\"\n[[lap]]\ntrack = \"zandvoort\"\nlap_s = [111.5, 117.5]\nbasis = \"pub\"\nsource = \"timing sheets\"\n";

    #[test]
    fn a_band_parses_and_judges_a_lap() {
        let t = CarTargets::from_toml_str(ONE).expect("parses");
        let band = t.lap_band("zandvoort").expect("band");
        assert_eq!(band.basis, Basis::Pub);
        assert!(band.contains(116.459));
        assert!(!band.contains(120.761));
        assert_eq!(band.verdict(120.761), "3.261 s over it");
        assert_eq!(band.verdict(110.5), "1.000 s under it");
        assert!(t.lap_band("magny_cours").is_none());
    }

    #[test]
    fn bad_bands_are_refused() {
        assert!(CarTargets::from_toml_str(&ONE.replace("[111.5, 117.5]", "[117.5, 111.5]")).is_err());
        assert!(CarTargets::from_toml_str(&ONE.replace("pub", "guess")).is_err());
        assert!(CarTargets::from_toml_str(&format!("{ONE}[[lap]]\ntrack = \"zandvoort\"\nlap_s = [1.0, 2.0]\nbasis = \"est\"\nsource = \"x\"\n")).is_err());
    }

    #[test]
    fn robot_lap_windows_parse_per_track_and_bad_ones_are_refused() {
        let window = |w: &str| CarTargets::from_toml_str(&format!("{ONE}[[robot_lap]]\ntrack = \"zandvoort\"\nlap_s = {w}\n"));
        let t = window("[120.81, 121.81]").expect("parses");
        assert_eq!(t.robot_lap("zandvoort"), Some([120.81, 121.81]));
        assert_eq!(t.robot_lap("magny_cours"), None);
        assert!(window("[121.81, 120.81]").is_err());
        assert!(window("[0, 120.81]").is_err());
        assert!(window("[120.81]").is_err());
        let twice = format!("{ONE}[[robot_lap]]\ntrack = \"zandvoort\"\nlap_s = [1.0, 2.0]\n[[robot_lap]]\ntrack = \"zandvoort\"\nlap_s = [1.0, 2.0]\n");
        assert!(CarTargets::from_toml_str(&twice).is_err());
    }

    #[test]
    fn the_data_has_one_target_file_per_car_and_every_band_names_a_library_track() {
        let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data");
        let library = apex_track::TrackLibrary::load(&data).expect("library");
        let all = CarTargets::all(&data).expect("target files");
        assert!(!all.is_empty());
        for t in &all {
            assert!(data.join(&t.car).is_file(), "{}: no such car file", t.car);
            assert_eq!(CarTargets::for_car(&data, &t.car).expect("unique").map(|f| f.car), Some(t.car.clone()));
            for track in t.lap.iter().map(|b| &b.track).chain(t.robot_lap.iter().map(|w| &w.track)) {
                assert!(library.get(track).is_some(), "{}: {track} is not in the track library", t.car);
            }
        }
    }
}
