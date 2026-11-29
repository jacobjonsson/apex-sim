use super::contract::CommandGrader;
use super::{Side, read_json};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

pub const GRADES: &str = "grades";

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Worse {
    A,
    B,
    Neither,
}

impl Worse {
    pub fn side(self) -> Option<Side> {
        match self {
            Worse::A => Some(Side::A),
            Worse::B => Some(Side::B),
            Worse::Neither => None,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Call {
    pub worse: Worse,
    pub severity: u8,
    pub confidence: f64,
    #[serde(default)]
    pub note: String,
}

impl Call {
    pub fn normalized(&self) -> Call {
        let severity = if self.worse == Worse::Neither { 0 } else { self.severity.min(3) };
        let worse = if severity == 0 { Worse::Neither } else { self.worse };
        Call { worse, severity, confidence: self.confidence.clamp(0.0, 1.0), note: self.note.clone() }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ItemGrade {
    pub id: String,
    pub categories: BTreeMap<String, Call>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GradeFile {
    pub grader: String,
    #[serde(default)]
    pub model: Option<String>,
    pub items: Vec<ItemGrade>,
}

impl GradeFile {
    pub fn item(&self, id: &str) -> Option<&ItemGrade> {
        self.items.iter().find(|i| i.id == id)
    }
}

pub fn load_all(out: &Path) -> Result<Vec<(GradeFile, PathBuf)>, String> {
    let dir = out.join(GRADES);
    let Ok(entries) = std::fs::read_dir(&dir) else { return Ok(Vec::new()) };
    let mut paths: Vec<PathBuf> = entries.filter_map(|e| e.ok().map(|e| e.path())).filter(|p| p.extension().is_some_and(|x| x == "json")).collect();
    paths.sort();
    let mut out = Vec::new();
    for p in paths {
        let mut g: GradeFile = read_json(&p)?;
        if g.grader.trim().is_empty() {
            g.grader = p.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
        }
        if out.iter().any(|(o, _): &(GradeFile, PathBuf)| o.grader == g.grader) {
            return Err(format!("{}: grader {:?} is graded twice", p.display(), g.grader));
        }
        out.push((g, p));
    }
    Ok(out)
}

pub fn json_in(text: &str) -> Option<&str> {
    let start = text.find('{')?;
    let end = text.rfind('}')?;
    (end > start).then(|| &text[start..=end])
}

pub fn prompt(packet: &Path, grades: &Path, name: &str) -> String {
    format!(
        "You are the visual grader \"{name}\". Read {}/README.md and follow it exactly: open every item's pictures in {}/items, grade every item and category, and answer with the JSON document only. Use \"{name}\" as the grader name.",
        super::slash(packet),
        super::slash(packet),
    ) + &format!(" The answer is saved to {} for you.", super::slash(grades))
}

pub fn run(grader: &CommandGrader, packet: &Path, out: &Path) -> Result<PathBuf, String> {
    let dir = out.join(GRADES);
    std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let grades = dir.join(format!("{}.json", grader.name));
    let _ = std::fs::remove_file(&grades);
    let abs = |p: &Path| std::path::absolute(p).unwrap_or_else(|_| p.to_path_buf());
    let (packet_abs, grades_abs) = (abs(packet), abs(&grades));
    let text = prompt(&packet_abs, &grades_abs, &grader.name);
    let fill = |s: &str| s.replace("{packet}", &super::slash(&packet_abs)).replace("{grades}", &super::slash(&grades_abs)).replace("{prompt}", &text);
    let argv: Vec<String> = grader.command.iter().map(|s| fill(s)).collect();
    let (program, args) = argv.split_first().ok_or_else(|| format!("grader {}: empty command", grader.name))?;
    println!("score: grader {} runs {program} in {}", grader.name, packet.display());
    let output = std::process::Command::new(program).args(args).current_dir(packet).output().map_err(|e| format!("grader {}: {program}: {e}", grader.name))?;
    let stdout = String::from_utf8_lossy(&output.stdout);
    std::fs::write(dir.join(format!("{}.log", grader.name)), format!("{stdout}\n--- stderr\n{}", String::from_utf8_lossy(&output.stderr))).map_err(|e| e.to_string())?;
    if !output.status.success() {
        return Err(format!("grader {} exited with {} (log in {})", grader.name, output.status, dir.join(format!("{}.log", grader.name)).display()));
    }
    if !grades.exists() {
        let doc = json_in(&stdout).ok_or_else(|| format!("grader {}: no JSON in its output (log in {})", grader.name, dir.display()))?;
        let mut g: GradeFile = serde_json::from_str(doc).map_err(|e| format!("grader {}: its answer is not a grades document: {e}", grader.name))?;
        g.grader = grader.name.clone();
        super::write_json(&grades, &g)?;
    }
    Ok(grades)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_call_of_neither_carries_no_severity() {
        let c = Call { worse: Worse::Neither, severity: 2, confidence: 1.4, note: String::new() }.normalized();
        assert_eq!((c.worse, c.severity, c.confidence), (Worse::Neither, 0, 1.0));
        let c = Call { worse: Worse::A, severity: 0, confidence: 0.5, note: String::new() }.normalized();
        assert_eq!(c.worse, Worse::Neither);
        let c = Call { worse: Worse::B, severity: 9, confidence: 0.5, note: String::new() }.normalized();
        assert_eq!((c.worse, c.severity), (Worse::B, 3));
    }

    #[test]
    fn the_json_is_found_in_a_chatty_answer() {
        assert_eq!(json_in("Here you go:\n```json\n{\"a\": {\"b\": 1}}\n```\n"), Some("{\"a\": {\"b\": 1}}"));
        assert_eq!(json_in("nothing"), None);
    }
}
