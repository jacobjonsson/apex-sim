//! Brake pads carried from one session to the next (APE-238).
//!
//! `drive` (the driving mode) writes the pads it ends a session with to
//! [`PADS_PATH`], one entry per car file:
//!
//! ```toml
//! ["cars/ff1600_placeholder.toml"]
//! pads_mm = [11.873, 11.873, 11.934, 11.934]   # friction material left, FL FR RL RR
//! ```
//!
//! and a session started with carried pads (`--pads carried`, or Pads
//! "Carried over" on the track screen) begins with them; with new pads
//! (the default) it begins with the car file's thickness and still writes
//! what it ends with. Delete an entry (or the file) to forget a car's
//! pads. Only the driver's car carries them; the robots always start on
//! new pads. Headless modes (`lap`, `preview`, ...) read the file but never
//! write it.

use std::collections::BTreeMap;
use std::path::Path;

/// Where the pads are kept, next to the session's other files.
pub const PADS_PATH: &str = "out/drive/brakes.toml";

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Entry {
    /// Friction material left on each corner's pads, FL FR RL RR [mm].
    pads_mm: [f64; 4],
}

const HEADER: &str = "# Brake pads carried from one `drive` session to the next (APE-238):\n\
# friction material left on each corner's pads [mm], FL FR RL RR, per car\n\
# file. Written when a drive session ends; delete an entry for new pads.\n\n";

fn read_all(text: &str) -> Result<BTreeMap<String, Entry>, String> {
    toml::from_str(text).map_err(|e| e.to_string())
}

/// The pads `car_file` last ended a session with [m], from the store's
/// text; None if it has none.
pub fn parse(text: &str, car_file: &str) -> Result<Option<[f64; 4]>, String> {
    let all = read_all(text)?;
    let Some(e) = all.get(car_file) else { return Ok(None) };
    if e.pads_mm.iter().any(|&mm| !(mm.is_finite() && mm >= 0.0)) {
        return Err(format!("{car_file}: pads_mm must be >= 0, got {:?}", e.pads_mm));
    }
    Ok(Some(e.pads_mm.map(|mm| mm * 1e-3)))
}

/// The store's text `before` (empty: none yet) with `car_file`'s pads set
/// to `pads` [m], the other cars' kept.
pub fn update(before: &str, car_file: &str, pads: [f64; 4]) -> Result<String, String> {
    let mut all = if before.trim().is_empty() { BTreeMap::new() } else { read_all(before)? };
    // Micrometres: what wear a lap makes shows.
    all.insert(car_file.to_string(), Entry { pads_mm: pads.map(|m| (m * 1e6).round() / 1e3) });
    Ok(format!("{HEADER}{}", toml::to_string(&all).map_err(|e| e.to_string())?))
}

/// The pads `car_file` last ended a session with [m] (None: none kept, or
/// no store yet).
pub fn load(path: &Path, car_file: &str) -> Result<Option<[f64; 4]>, String> {
    match std::fs::read_to_string(path) {
        Ok(text) => parse(&text, car_file).map_err(|e| format!("{}: {e}", path.display())),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(format!("{}: {e}", path.display())),
    }
}

/// Keep `pads` [m] as `car_file`'s.
pub fn save(path: &Path, car_file: &str, pads: [f64; 4]) -> Result<(), String> {
    let before = match std::fs::read_to_string(path) {
        Ok(t) => t,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => String::new(),
        Err(e) => return Err(format!("{}: {e}", path.display())),
    };
    let text = update(&before, car_file, pads).map_err(|e| format!("{}: {e}", path.display()))?;
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    std::fs::write(path, text).map_err(|e| format!("{}: {e}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pads_round_trip_per_car_and_keep_the_others() {
        let a = update("", "cars/a.toml", [11.8734e-3, 11.8734e-3, 11.9e-3, 11.9e-3]).unwrap();
        assert!(a.starts_with("# Brake pads"), "{a}");
        assert_eq!(parse(&a, "cars/a.toml").unwrap(), Some([11.873e-3, 11.873e-3, 11.9e-3, 11.9e-3]));
        assert_eq!(parse(&a, "cars/b.toml").unwrap(), None);
        let ab = update(&a, "cars/b.toml", [20e-3; 4]).unwrap();
        assert_eq!(parse(&ab, "cars/a.toml").unwrap(), parse(&a, "cars/a.toml").unwrap());
        assert_eq!(parse(&ab, "cars/b.toml").unwrap(), Some([20e-3; 4]));
        let again = update(&ab, "cars/a.toml", [1e-3; 4]).unwrap();
        assert_eq!(parse(&again, "cars/a.toml").unwrap(), Some([1e-3; 4]));
        assert_eq!(parse(&again, "cars/b.toml").unwrap(), Some([20e-3; 4]));
        assert!(parse("[\"cars/a.toml\"]\npads_mm = [1.0, -1.0, 1.0, 1.0]\n", "cars/a.toml").is_err());
        assert!(parse("[\"cars/a.toml\"]\npads = [1.0, 1.0, 1.0, 1.0]\n", "cars/a.toml").is_err());
    }

    #[test]
    fn a_missing_store_is_none_and_save_makes_it() {
        let dir = std::env::temp_dir().join(format!("apex-pads-{}", std::process::id()));
        let path = dir.join("brakes.toml");
        let _ = std::fs::remove_dir_all(&dir);
        assert_eq!(load(&path, "cars/a.toml").unwrap(), None);
        save(&path, "cars/a.toml", [5e-3; 4]).unwrap();
        assert_eq!(load(&path, "cars/a.toml").unwrap(), Some([5e-3; 4]));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
