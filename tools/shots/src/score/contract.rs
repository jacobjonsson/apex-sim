use serde::Deserialize;
use std::path::{Path, PathBuf};

pub const DEFAULT_PATH: &str = "data/visual/scoring.toml";

#[derive(Debug, Clone, Deserialize)]
pub struct Contract {
    pub policy: Policy,
    pub deterministic: Deterministic,
    #[serde(rename = "category")]
    pub categories: Vec<Category>,
    #[serde(default, rename = "grader")]
    pub graders: Vec<CommandGrader>,
}

#[derive(Debug, Clone, Copy, Deserialize)]
pub struct Policy {
    pub calibration_min_caught: f64,
    pub calibration_max_false_alarms: f64,
    pub min_graders: usize,
    pub min_confidence: f64,
    pub fail_severity: u8,
    pub disagree_severity: u8,
}

#[derive(Debug, Clone, Copy, Deserialize)]
pub struct Deterministic {
    pub blank_luma_span: f64,
    pub black_pixel_growth: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Applies {
    Stills,
    Sequences,
}

#[derive(Debug, Clone, Deserialize)]
pub struct Category {
    pub name: String,
    pub question: String,
    pub applies: Applies,
}

#[derive(Debug, Clone, Deserialize)]
pub struct CommandGrader {
    pub name: String,
    pub command: Vec<String>,
}

impl Contract {
    pub fn parse(text: &str) -> Result<Contract, String> {
        let c: Contract = toml::from_str(text).map_err(|e| e.to_string())?;
        if c.categories.is_empty() {
            return Err("the contract names no [[category]]".into());
        }
        if c.policy.min_graders == 0 {
            return Err("policy.min_graders must be at least 1".into());
        }
        Ok(c)
    }

    pub fn load(path: &Path) -> Result<Contract, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Contract::parse(&text).map_err(|e| format!("{}: {e}", path.display()))
    }

    pub fn default_path() -> PathBuf {
        let here = PathBuf::from(DEFAULT_PATH);
        if here.exists() {
            return here;
        }
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").join(DEFAULT_PATH)
    }

    pub fn for_stills(&self) -> impl Iterator<Item = &Category> {
        self.categories.iter().filter(|c| c.applies == Applies::Stills)
    }

    pub fn grader(&self, name: &str) -> Result<&CommandGrader, String> {
        self.graders.iter().find(|g| g.name == name).ok_or_else(|| {
            let known: Vec<&str> = self.graders.iter().map(|g| g.name.as_str()).collect();
            format!("no grader {name:?} in the contract (known: {})", known.join(", "))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_shipped_contract_parses_with_every_category() {
        let c = Contract::load(&Contract::default_path()).unwrap();
        let names: Vec<&str> = c.categories.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names, ["geometry", "materials", "lighting", "temporal", "artifacts"]);
        assert_eq!(c.for_stills().count(), 4);
        assert!(c.policy.min_graders >= 2, "agreement needs two graders");
        assert!(c.grader("claude-opus").is_ok() && c.grader("nobody").is_err());
    }
}
