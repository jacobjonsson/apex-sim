//! `--summary FILE` for the headless rigs (APE-372): a rig's key numbers by
//! name, as JSON, for `cargo xtask envelope` and anyone else who would
//! otherwise parse the printout.
//!
//! The file:
//!
//! ```json
//! { "mode": "chassis-rig", "car": "cars/ff1600_placeholder.toml", "pass": true, "failure": null,
//!   "metrics": [ { "name": "validation.zero_to_100", "value": 5.22, "unit": "s",
//!                  "target": { "min": 4.8, "max": 6.5, "basis": "pub", "source": "..." } } ] }
//! ```
//!
//! Names are dotted, `group.metric`, unique in a file; a value that is not
//! finite is written `null`. Values are written with Rust's shortest
//! round-trip formatting, so a deterministic rig's file is bit-for-bit the
//! same run to run.

use std::fmt::Write as _;
use std::path::Path;

/// A band a metric is judged against where it is measured.
#[derive(Debug, Clone, PartialEq)]
pub struct RigTarget {
    pub min: f64,
    pub max: f64,
    /// reg, pub or est (docs/VALIDATION.md).
    pub basis: String,
    pub source: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct RigMetric {
    pub name: String,
    pub value: f64,
    pub unit: String,
    pub target: Option<RigTarget>,
}

/// A rig's numbers, gathered as it runs.
#[derive(Debug, Clone, Default)]
pub struct RigSummary {
    pub metrics: Vec<RigMetric>,
}

impl RigSummary {
    pub fn add(&mut self, name: impl Into<String>, unit: &str, value: f64) {
        self.push(RigMetric { name: name.into(), value, unit: unit.into(), target: None });
    }

    pub fn add_judged(&mut self, name: impl Into<String>, unit: &str, value: f64, target: RigTarget) {
        self.push(RigMetric { name: name.into(), value, unit: unit.into(), target: Some(target) });
    }

    fn push(&mut self, m: RigMetric) {
        debug_assert!(!self.metrics.iter().any(|o| o.name == m.name), "metric {} twice", m.name);
        self.metrics.push(m);
    }

    /// The JSON document; `extra` are further top-level `"key": value`
    /// pairs, already JSON.
    pub fn to_json(&self, mode: &str, car: Option<&str>, failure: Option<&str>, extra: &[(&str, String)]) -> String {
        let mut s = String::from("{\n");
        let _ = writeln!(s, "  \"mode\": {},", quote(mode));
        let _ = writeln!(s, "  \"car\": {},", car.map_or("null".into(), quote));
        let _ = writeln!(s, "  \"pass\": {},", failure.is_none());
        let _ = writeln!(s, "  \"failure\": {},", failure.map_or("null".into(), quote));
        for (k, v) in extra {
            let _ = writeln!(s, "  {}: {v},", quote(k));
        }
        s.push_str("  \"metrics\": [");
        for (i, m) in self.metrics.iter().enumerate() {
            let _ = write!(s, "{}\n    {{\"name\": {}, \"value\": {}, \"unit\": {}", if i == 0 { "" } else { "," }, quote(&m.name), number(m.value), quote(&m.unit));
            if let Some(t) = &m.target {
                let _ = write!(s, ", \"target\": {{\"min\": {}, \"max\": {}, \"basis\": {}, \"source\": {}}}", number(t.min), number(t.max), quote(&t.basis), quote(&t.source));
            }
            s.push('}');
        }
        s.push_str(if self.metrics.is_empty() { "]\n}\n" } else { "\n  ]\n}\n" });
        s
    }

    /// Write [`Self::to_json`] to `path`, making its directory.
    pub fn write(&self, path: &Path, mode: &str, car: Option<&str>, failure: Option<&str>, extra: &[(&str, String)]) -> std::io::Result<()> {
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir)?;
        }
        std::fs::write(path, self.to_json(mode, car, failure, extra))
    }
}

/// A JSON number, `null` when not finite.
pub fn number(v: f64) -> String {
    if v.is_finite() { format!("{v:?}") } else { "null".into() }
}

/// A JSON string.
pub fn quote(s: &str) -> String {
    let mut q = String::with_capacity(s.len() + 2);
    q.push('"');
    for c in s.chars() {
        match c {
            '"' => q.push_str("\\\""),
            '\\' => q.push_str("\\\\"),
            '\n' => q.push_str("\\n"),
            '\r' => q.push_str("\\r"),
            '\t' => q.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(q, "\\u{:04x}", c as u32);
            }
            c => q.push(c),
        }
    }
    q.push('"');
    q
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn writes_names_values_and_targets() {
        let mut s = RigSummary::default();
        s.add("a.b", "s", 5.22);
        s.add("a.nan", "-", f64::NAN);
        s.add_judged("v.mass", "kg", 500.0, RigTarget { min: 500.0, max: 510.0, basis: "reg".into(), source: "S1 \"art. 13\"".into() });
        let j = s.to_json("chassis-rig", Some("cars/c.toml"), None, &[("extra", "[1, 2]".into())]);
        assert!(j.contains("\"pass\": true"));
        assert!(j.contains("{\"name\": \"a.b\", \"value\": 5.22, \"unit\": \"s\"}"));
        assert!(j.contains("\"value\": null"));
        assert!(j.contains("\"target\": {\"min\": 500.0, \"max\": 510.0, \"basis\": \"reg\", \"source\": \"S1 \\\"art. 13\\\"\"}"));
        assert!(j.contains("\"extra\": [1, 2],"));
        let failed = RigSummary::default().to_json("tire-rig", None, Some("no file"), &[]);
        assert!(failed.contains("\"pass\": false") && failed.contains("\"failure\": \"no file\"") && failed.contains("\"metrics\": []"));
    }

    #[test]
    fn numbers_round_trip() {
        for v in [0.1 + 0.2, 1e-7, 123456789.125, -0.0] {
            assert_eq!(number(v).parse::<f64>().unwrap().to_bits(), v.to_bits());
        }
    }
}
