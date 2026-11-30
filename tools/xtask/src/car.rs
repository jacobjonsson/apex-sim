use super::envelope::Reference;
use apex_vehicle::params::{car_file_for, car_id};
use std::fs;
use std::path::Path;

pub(crate) const DEFAULT_CAR: &str = "ff1600";
pub(crate) const DEFAULT_TRACK: &str = "zandvoort";
pub(crate) const UNNAMED_SPEC_CAR: &str = "cars/ff1600_placeholder.toml";
const REFERENCE_DIR: &str = "data/reference";
const SCENARIO_DIR: &str = "data/scenarios";

#[derive(Debug, Clone, Default, PartialEq)]
pub(crate) struct CarSpec {
    pub(crate) id: String,
    pub(crate) car: String,
    pub(crate) reference: String,
    pub(crate) version: String,
    pub(crate) track: String,
    pub(crate) scenarios: Vec<String>,
    pub(crate) found_scenarios: Vec<String>,
    pub(crate) has_reference: bool,
}

impl CarSpec {
    pub(crate) fn resolve(root: &Path, id: &str) -> Result<Self, String> {
        let found = reference_for(root, id);
        let has_reference = found.is_some();
        let (reference, header) = match found {
            Some(path) => {
                let text = fs::read_to_string(root.join(&path)).map_err(|e| format!("{path}: {e}"))?;
                let r: Reference = toml::from_str(&text.replace("\r\n", "\n")).map_err(|e| format!("{path}: {e}"))?;
                (path, Some(r))
            }
            None => (format!("{REFERENCE_DIR}/{id}_v1.toml"), None),
        };
        let car = match &header {
            Some(r) => r.car.clone(),
            None => car_file_for(&root.join("data"), id).ok_or_else(|| format!("no car {id:?}: no data/cars/{id}.toml nor {id}_placeholder.toml (cars: {})", car_ids(root).join(", ")))?,
        };
        if car_id(&car) != id {
            return Err(format!("{reference} is for {car}, whose id is {}, not {id}", car_id(&car)));
        }
        let found_scenarios = scenarios_of(root, id, &car);
        let (version, track, scenarios) = match header {
            Some(r) => (r.version, r.track, r.conditions.scenarios),
            None => (format!("{id} v1"), DEFAULT_TRACK.to_string(), found_scenarios.clone()),
        };
        Ok(Self { id: id.to_string(), car, reference, version, track, scenarios, found_scenarios, has_reference })
    }

    pub(crate) fn title(&self) -> String {
        self.id.to_uppercase()
    }

    pub(crate) fn tire_files(&self, root: &Path) -> [(String, String); 2] {
        let table = fs::read_to_string(root.join("data").join(&self.car)).ok().and_then(|t| t.parse::<toml::Table>().ok()).unwrap_or_default();
        let part = |axle: &str, part: &str| {
            let rel = table.get(axle).and_then(|a| a.get(part)).and_then(|v| v.as_str()).unwrap_or_default();
            format!("data/{rel}")
        };
        [(part("front", "tire"), part("front", "wheel")), (part("rear", "tire"), part("rear", "wheel"))]
    }
}

pub(crate) fn parse_car(args: &[String]) -> Result<(String, Vec<String>), String> {
    let mut id = DEFAULT_CAR.to_string();
    let mut rest = Vec::new();
    let mut it = args.iter();
    while let Some(a) = it.next() {
        if a == "--car" {
            id = it.next().ok_or("--car needs a car id (the car file's name without _placeholder: ff1600)")?.clone();
        } else {
            rest.push(a.clone());
        }
    }
    Ok((id, rest))
}

fn version_of(name: &str, id: &str) -> Option<u32> {
    name.strip_prefix(id)?.strip_prefix("_v")?.strip_suffix(".toml")?.parse().ok()
}

pub(crate) fn reference_for(root: &Path, id: &str) -> Option<String> {
    let entries = fs::read_dir(root.join(REFERENCE_DIR)).ok()?;
    entries
        .filter_map(|e| e.ok()?.file_name().into_string().ok())
        .filter_map(|n| version_of(&n, id).map(|v| (v, n)))
        .max()
        .map(|(_, n)| format!("{REFERENCE_DIR}/{n}"))
}

pub(crate) fn with_reference(root: &Path) -> Vec<String> {
    let mut ids: Vec<String> = car_ids(root).into_iter().filter(|id| reference_for(root, id).is_some()).collect();
    ids.sort();
    ids
}

pub(crate) fn car_ids(root: &Path) -> Vec<String> {
    let Ok(entries) = fs::read_dir(root.join("data/cars")) else { return Vec::new() };
    let mut ids: Vec<String> = entries
        .filter_map(|e| e.ok()?.file_name().into_string().ok())
        .filter(|n| n.ends_with(".toml"))
        .map(|n| car_id(&format!("cars/{n}")).to_string())
        .collect();
    ids.sort();
    ids.dedup();
    ids
}

pub(crate) struct ScenarioFile {
    pub(crate) name: String,
    pub(crate) car: String,
    pub(crate) track: String,
    pub(crate) suite: String,
}

pub(crate) fn scenario_file(root: &Path, name: &str) -> Option<ScenarioFile> {
    let text = fs::read_to_string(root.join(SCENARIO_DIR).join(format!("{name}.toml"))).ok()?;
    let t: toml::Table = text.parse().ok()?;
    let s = |k: &str| t.get(k).and_then(|v| v.as_str()).map(String::from);
    Some(ScenarioFile { name: s("name")?, car: s("car").unwrap_or_else(|| UNNAMED_SPEC_CAR.into()), track: s("track")?, suite: s("suite").unwrap_or_else(|| "quick".into()) })
}

pub(crate) fn scenarios_of(root: &Path, id: &str, car: &str) -> Vec<String> {
    let Ok(entries) = fs::read_dir(root.join(SCENARIO_DIR)) else { return Vec::new() };
    let mut names: Vec<String> = entries
        .filter_map(|e| e.ok()?.file_name().into_string().ok())
        .filter_map(|n| n.strip_suffix(".toml").map(String::from))
        .filter_map(|n| scenario_file(root, &n))
        .filter(|s| s.name.starts_with(&format!("{id}_")) && s.suite == "quick" && s.car.replace('\\', "/") == car)
        .map(|s| s.name)
        .collect();
    names.sort();
    names
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_ff1600_resolves_from_its_reference() {
        let root = super::super::root();
        let s = CarSpec::resolve(&root, DEFAULT_CAR).expect("the FF1600");
        assert_eq!((s.car.as_str(), s.reference.as_str(), s.version.as_str(), s.track.as_str()), ("cars/ff1600_placeholder.toml", "data/reference/ff1600_v1.toml", "ff1600 v1", "zandvoort"));
        assert_eq!(s.scenarios, ["ff1600_launch", "ff1600_braking", "ff1600_skidpad", "ff1600_kerb"]);
        assert!(s.has_reference && s.found_scenarios.contains(&"ff1600_kerb".to_string()));
        assert_eq!(s.tire_files(&root)[1], ("data/tires/ff1600_rear_placeholder.toml".into(), "data/wheels/ff1600_rear_placeholder.toml".into()));
        assert_eq!(s.title(), "FF1600");
        assert!(with_reference(&root).contains(&DEFAULT_CAR.to_string()));
    }

    #[test]
    fn an_unknown_car_names_the_cars_there_are() {
        let e = CarSpec::resolve(&super::super::root(), "nope").unwrap_err();
        assert!(e.contains("ff1600"), "{e}");
    }

    #[test]
    fn reference_versions_and_the_car_flag() {
        assert_eq!(version_of("ff1600_v12.toml", "ff1600"), Some(12));
        assert_eq!(version_of("ff1600_v1.toml", "ff16"), None);
        let args: Vec<String> = ["--twice", "--car", "f4"].iter().map(|s| s.to_string()).collect();
        assert_eq!(parse_car(&args).unwrap(), ("f4".to_string(), vec!["--twice".to_string()]));
        assert!(parse_car(&["--car".to_string()]).is_err());
    }
}
