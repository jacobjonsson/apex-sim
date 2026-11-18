//! The verification result schema every validator writes and one parser
//! reads (APE-330): `cargo xtask verify` (out/verify/summary.json),
//! `drive scenario` (out/scenario/result.json), and the evidence bundles
//! built from them (`manifest.json`, APE-331). `cargo xtask report PATH`
//! reads any of them. docs/VERIFICATION.md describes the workflow.
//!
//! A [`Report`] is one run of a tool: its overall [`Status`], the exact
//! command that made it, its [`Provenance`] (commit, branch, uncommitted
//! files, the approved-reference commit, machine, compiler) and its
//! [`Check`]s. A check has its own status, the inputs and seed that
//! decide it, its numbers as [`Metric`]s (value, unit, the threshold and
//! where that threshold comes from: [`Source`]), named [`Assertion`]s,
//! the [`Artifact`]s that show it (logs, summaries, shots, traces, with
//! SHA-256 once bundled), why it failed or needs review, and the command
//! that reruns just it.
//!
//! Status: `pass`, `fail` or `needs_review`. Needs review is neither a
//! pass nor a failure: a reference was missing (no baseline to compare
//! with, no lap window), or one was changed on the branch being verified
//! (APE-332). A person decides; tools must not report it as success. The
//! worst check sets the report's status (fail over needs_review over
//! pass); [`Status::exit_code`] maps it to 0, 1 and 3.
//!
//! The schema is versioned ([`SCHEMA`], [`SCHEMA_VERSION`]): fields are
//! only added within a version (readers ignore what they do not know, and
//! default what is missing); renaming or removing one, or changing its
//! meaning, takes a new version, and [`Report::from_json`] refuses
//! versions newer than it knows.

pub mod bundle;
pub mod provenance;
pub mod sha256;

use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

pub use provenance::{Machine, Provenance};

/// The schema's name: the `schema` field of every report.
pub const SCHEMA: &str = "apex-sim/verification-result";
/// Its version: the `schema_version` field.
pub const SCHEMA_VERSION: u32 = 1;

/// A check's or a report's outcome.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Status {
    #[default]
    Pass,
    /// Not judged against an approved reference: a person decides.
    NeedsReview,
    Fail,
}

impl Status {
    /// The worst of `statuses` (pass when there are none).
    pub fn worst(statuses: impl IntoIterator<Item = Status>) -> Status {
        statuses.into_iter().max().unwrap_or(Status::Pass)
    }

    /// A tool's exit code for it: 0 pass, 1 fail, 3 needs review (2 stays
    /// a usage error).
    pub fn exit_code(self) -> u8 {
        match self {
            Status::Pass => 0,
            Status::Fail => 1,
            Status::NeedsReview => 3,
        }
    }

    pub fn word(self) -> &'static str {
        match self {
            Status::Pass => "PASS",
            Status::Fail => "FAIL",
            Status::NeedsReview => "NEEDS REVIEW",
        }
    }
}

/// One run of a tool.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Report {
    pub schema: String,
    pub schema_version: u32,
    /// What made it: "xtask verify", "drive scenario".
    pub tool: String,
    pub status: Status,
    /// When it started, UTC (`2026-11-17T01:05:00Z`).
    pub started_utc: String,
    /// Wall time [s].
    pub seconds: f64,
    /// The command that made it, as typed from the workspace root.
    pub command: String,
    /// The tool's options.
    #[serde(default)]
    pub config: Value,
    pub provenance: Provenance,
    pub checks: Vec<Check>,
    /// How to rebuild the tree it ran on (set by the bundle).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reproduce: Option<Reproduce>,
    /// The evidence bundle it is the manifest of.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bundle: Option<BundleInfo>,
}

/// One thing judged.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Check {
    /// Stable and unique in the report: `verify.lap`, `test.apex-vehicle.validation::ff1600_targets`,
    /// `scenario.spin_recovery.seed-3`, `refs.perf_baseline`.
    pub id: String,
    pub status: Status,
    /// One line for a table.
    pub summary: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub seconds: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub seed: Option<u64>,
    /// What decides the result besides the code: track, car, laps, `--set`
    /// values.
    #[serde(default, skip_serializing_if = "Value::is_null")]
    pub inputs: Value,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub metrics: Vec<Metric>,
    /// Named pass/fail conditions without a number of their own.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub assertions: Vec<Assertion>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub evidence: Vec<Artifact>,
    /// Why it failed (an excerpt; the logs have the rest).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub failure: Option<String>,
    /// Why it needs review.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub review: Vec<String>,
    /// The command that reruns just this check, from the workspace root.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rerun: Option<String>,
    /// The tool's own numbers beyond the metrics (free form).
    #[serde(default, skip_serializing_if = "Value::is_null")]
    pub details: Value,
}

impl Check {
    pub fn new(id: impl Into<String>) -> Self {
        Self { id: id.into(), ..Self::default() }
    }

    /// The status its parts give: failed when `failed`, else the worst
    /// metric and assertion, needs review when a reason is given.
    pub fn settle(&mut self, failed: bool) {
        let parts = self.metrics.iter().filter_map(|m| m.status).chain(self.assertions.iter().map(|a| if a.pass { Status::Pass } else { Status::Fail }));
        let mut s = Status::worst(parts);
        if failed {
            s = Status::Fail;
        }
        if s == Status::Pass && !self.review.is_empty() {
            s = Status::NeedsReview;
        }
        self.status = s;
    }
}

/// A number a check measured.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Metric {
    pub name: String,
    /// None: not measured.
    pub value: Option<f64>,
    /// SI or the unit the name says: "s", "ms", "us", "fps", "count", "%".
    pub unit: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub threshold: Option<Threshold>,
    /// Its verdict against the threshold; None when it has none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub status: Option<Status>,
}

impl Metric {
    /// A number with no threshold: reported, not judged.
    pub fn info(name: impl Into<String>, value: Option<f64>, unit: &str) -> Self {
        Self { name: name.into(), value, unit: unit.into(), threshold: None, status: None }
    }

    /// A number judged against `threshold`: unmeasured fails.
    pub fn judged(name: impl Into<String>, value: Option<f64>, unit: &str, threshold: Threshold) -> Self {
        let status = Some(match value {
            Some(v) if threshold.holds(v) => Status::Pass,
            _ => Status::Fail,
        });
        Self { name: name.into(), value, unit: unit.into(), threshold: Some(threshold), status }
    }
}

/// The range a metric must stay in, and where the range comes from.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Threshold {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max: Option<f64>,
    pub source: Source,
}

impl Threshold {
    pub fn at_most(max: f64, source: Source) -> Self {
        Self { min: None, max: Some(max), source }
    }

    pub fn at_least(min: f64, source: Source) -> Self {
        Self { min: Some(min), max: None, source }
    }

    pub fn between(min: f64, max: f64, source: Source) -> Self {
        Self { min: Some(min), max: Some(max), source }
    }

    pub fn holds(&self, v: f64) -> bool {
        v.is_finite() && self.min.is_none_or(|m| v >= m) && self.max.is_none_or(|m| v <= m)
    }
}

/// Where a threshold comes from.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Source {
    pub kind: SourceKind,
    /// The file (and key or item) that holds it:
    /// `data/tracks/library.toml#zandvoort.robot_lap`.
    pub reference: String,
    /// The commit its approved value was read at (APE-332), when read
    /// from git rather than the working tree.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub revision: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

impl Source {
    pub fn new(kind: SourceKind, reference: impl Into<String>) -> Self {
        Self { kind, reference: reference.into(), revision: None, note: None }
    }

    pub fn at(mut self, revision: Option<String>) -> Self {
        self.revision = revision;
        self
    }

    pub fn note(mut self, note: impl Into<String>) -> Self {
        self.note = Some(note.into());
        self
    }
}

/// What kind of truth a threshold stands for: measured real-world targets
/// are kept apart from estimates and from our own policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SourceKind {
    /// Measured on the real thing (a car, a track).
    Measured,
    /// Fixed by regulations.
    Regulatory,
    /// Published for the real thing, not measured by us.
    Published,
    /// Our estimate: plausible, not measured.
    Estimated,
    /// Our own earlier result (a perf baseline, a robot lap window): a
    /// regression reference, not real-world truth.
    Baseline,
    /// A rule we set (a budget, zero warnings, a tolerance).
    #[default]
    Policy,
    /// Several of the above, tagged per value where it lives.
    Mixed,
}

/// A named pass/fail condition.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Assertion {
    pub name: String,
    pub pass: bool,
    #[serde(default)]
    pub detail: String,
}

/// A file that shows a check's result.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Artifact {
    /// "log", "summary", "shot", "trace", "replay", "csv", "diff".
    pub role: String,
    /// Where it is: relative to the workspace root before bundling, to the
    /// bundle afterwards.
    pub path: String,
    /// Content hash, hex (set when bundled or hashed in place).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sha256: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bytes: Option<u64>,
    /// Where it was copied from (bundled artifacts).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
}

impl Artifact {
    pub fn new(role: &str, path: impl AsRef<Path>) -> Self {
        Self { role: role.into(), path: slash(path.as_ref()), ..Self::default() }
    }

    /// The `sha256:<hex>` reference: stable whatever directory it is in.
    pub fn reference(&self) -> Option<String> {
        self.sha256.as_ref().map(|h| format!("sha256:{h}"))
    }

    /// Hash it where it is (relative to `root`); false when it is missing.
    pub fn hash_in_place(&mut self, root: &Path) -> bool {
        match sha256::of_file(&root.join(&self.path)) {
            Ok((h, n)) => {
                self.sha256 = Some(h);
                self.bytes = Some(n);
                true
            }
            Err(_) => false,
        }
    }
}

/// How to rebuild the tree a report ran on.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Reproduce {
    /// The commit to start from.
    pub commit: Option<String>,
    /// `git diff HEAD --binary` of the uncommitted changes (bundle path).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub diff: Option<Artifact>,
    /// Untracked files, copied (bundle paths), relative to the root.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub untracked: Vec<Artifact>,
    /// Untracked files too big to copy, by name only.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub untracked_not_copied: Vec<String>,
    /// The steps, as shell commands from a fresh worktree.
    pub steps: Vec<String>,
}

/// The bundle a report is the manifest of.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct BundleInfo {
    /// The directory name: `<UTC time>-<commit>-<digest prefix>`.
    pub id: String,
    /// SHA-256 of the manifest without this block: names the content.
    pub digest: String,
    /// Where it was written, relative to the workspace root.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dir: Option<String>,
}

impl Report {
    /// A report of `tool` made by `command`, its status from its checks.
    pub fn new(tool: &str, command: String, started_utc: String, seconds: f64, config: Value, provenance: Provenance, checks: Vec<Check>) -> Self {
        let status = Status::worst(checks.iter().map(|c| c.status));
        Self { schema: SCHEMA.into(), schema_version: SCHEMA_VERSION, tool: tool.into(), status, started_utc, seconds, command, config, provenance, checks, reproduce: None, bundle: None }
    }

    /// Recompute the status from the checks.
    pub fn settle(&mut self) {
        self.status = Status::worst(self.checks.iter().map(|c| c.status));
    }

    /// Parse a report, refusing other schemas and newer versions.
    pub fn from_json(text: &str) -> Result<Self, String> {
        let v: Value = serde_json::from_str(text).map_err(|e| format!("not JSON: {e}"))?;
        match (v["schema"].as_str(), v["schema_version"].as_u64()) {
            (Some(SCHEMA), Some(n)) if n <= u64::from(SCHEMA_VERSION) => {}
            (Some(SCHEMA), Some(n)) => return Err(format!("schema version {n} is newer than this reader's {SCHEMA_VERSION}")),
            (Some(s), _) => return Err(format!("schema {s:?}, not {SCHEMA:?}")),
            (None, _) => return Err(format!("no `schema` field: not a {SCHEMA} report (an older summary?)")),
        }
        serde_json::from_value(v).map_err(|e| format!("bad {SCHEMA} report: {e}"))
    }

    pub fn to_json(&self) -> String {
        serde_json::to_string_pretty(self).unwrap_or_default() + "\n"
    }

    /// Read a report: a JSON file, or a directory holding `manifest.json`
    /// (a bundle), `result.json` or `summary.json`. Also the directory
    /// itself (relative paths in the report resolve against it).
    pub fn read(path: &Path) -> Result<(Self, PathBuf), String> {
        let (file, dir) = if path.is_dir() {
            let f = ["manifest.json", "result.json", "summary.json"].iter().map(|n| path.join(n)).find(|p| p.is_file()).ok_or(format!("{}: no manifest.json, result.json or summary.json", path.display()))?;
            (f, path.to_path_buf())
        } else {
            (path.to_path_buf(), path.parent().map_or_else(|| PathBuf::from("."), Path::to_path_buf))
        };
        let text = std::fs::read_to_string(&file).map_err(|e| format!("{}: {e}", file.display()))?;
        let r = Self::from_json(&text).map_err(|e| format!("{}: {e}", file.display()))?;
        Ok((r, dir))
    }

    pub fn count(&self, s: Status) -> usize {
        self.checks.iter().filter(|c| c.status == s).count()
    }

    /// For people: the verdict, the provenance, every check in a line, and
    /// for each one not passing why, its evidence and its rerun command.
    pub fn render(&self) -> String {
        let mut s = String::new();
        let p = &self.provenance;
        let _ = writeln!(s, "{} {}: {} ({} checks: {} pass, {} fail, {} need review)", self.tool, self.started_utc, self.status.word(), self.checks.len(), self.count(Status::Pass), self.count(Status::Fail), self.count(Status::NeedsReview));
        let _ = writeln!(
            s,
            "  commit {}{} on {}; references from {}; {}",
            p.commit.as_deref().map_or("?", |c| &c[..c.len().min(10)]),
            if p.dirty { format!(" + {} uncommitted", p.changed.len()) } else { String::new() },
            p.branch.as_deref().unwrap_or("?"),
            p.reference_commit.as_deref().map_or("the working tree", |c| &c[..c.len().min(10)]),
            p.machine.line()
        );
        let _ = writeln!(s, "  command: {}", self.command);
        if let Some(b) = &self.bundle {
            let _ = writeln!(s, "  bundle {} (sha256 {})", b.id, &b.digest[..b.digest.len().min(16)]);
        }
        s.push('\n');
        let w = self.checks.iter().map(|c| c.id.len()).max().unwrap_or(0);
        for c in &self.checks {
            let _ = writeln!(s, "  {:<w$}  {:<12}  {}", c.id, c.status.word(), c.summary);
        }
        for c in self.checks.iter().filter(|c| c.status != Status::Pass) {
            let _ = writeln!(s, "\n--- {} {} ---", c.id, c.status.word());
            if let Some(f) = &c.failure {
                for l in f.lines().take(30) {
                    let _ = writeln!(s, "  {l}");
                }
            }
            for r in &c.review {
                let _ = writeln!(s, "  review: {r}");
            }
            for m in c.metrics.iter().filter(|m| m.status.is_some_and(|x| x != Status::Pass)) {
                let t = m.threshold.as_ref();
                let range = t.map_or(String::new(), |t| format!(" (allowed {}..{}, {:?} {}{})", t.min.map_or("".into(), |x| format!("{x}")), t.max.map_or("".into(), |x| format!("{x}")), t.source.kind, t.source.reference, t.source.revision.as_deref().map_or(String::new(), |r| format!(" @ {}", &r[..r.len().min(10)]))));
                let _ = writeln!(s, "  metric {} = {} {}{range}", m.name, m.value.map_or("-".into(), |v| format!("{v}")), m.unit);
            }
            for a in c.assertions.iter().filter(|a| !a.pass) {
                let _ = writeln!(s, "  assertion {}: {}", a.name, a.detail);
            }
            for e in &c.evidence {
                let _ = writeln!(s, "  evidence {}: {}{}", e.role, e.path, e.sha256.as_deref().map_or(String::new(), |h| format!(" (sha256 {})", &h[..12])));
            }
            if let Some(r) = &c.rerun {
                let _ = writeln!(s, "  rerun: {r}");
            }
        }
        if let Some(r) = self.reproduce.as_ref().filter(|_| self.status != Status::Pass) {
            let _ = writeln!(s, "\nreproduce the tree:");
            for step in &r.steps {
                let _ = writeln!(s, "  {step}");
            }
        }
        s
    }
}

/// A path with forward slashes.
pub fn slash(p: &Path) -> String {
    p.display().to_string().replace('\\', "/")
}

/// `args` as one shell line, quoting what needs it.
pub fn shell_join<S: AsRef<str>>(args: &[S]) -> String {
    args.iter()
        .map(|a| {
            let a = a.as_ref();
            if !a.is_empty() && a.chars().all(|c| c.is_ascii_alphanumeric() || "-_./:=,+@%".contains(c)) { a.to_string() } else { format!("'{}'", a.replace('\'', "'\\''")) }
        })
        .collect::<Vec<_>>()
        .join(" ")
}

/// Now, UTC, as `2026-11-17T01:05:00Z`.
pub fn utc_now() -> String {
    let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
    utc(secs)
}

/// Seconds since 1970 as an ISO 8601 UTC time.
pub fn utc(secs: u64) -> String {
    // Days to civil date (Howard Hinnant's algorithm).
    let z = (secs / 86_400) as i64 + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + i64::from(m <= 2);
    let t = secs % 86_400;
    format!("{y:04}-{m:02}-{d:02}T{:02}:{:02}:{:02}Z", t / 3600, t / 60 % 60, t % 60)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn report() -> Report {
        let mut lap = Check::new("verify.lap");
        lap.metrics.push(Metric::judged("lap_2_time", Some(121.5), "s", Threshold::between(120.94, 121.94, Source::new(SourceKind::Baseline, "data/tracks/library.toml#zandvoort.robot_lap"))));
        lap.evidence.push(Artifact::new("log", "out/verify/lap.log"));
        lap.rerun = Some("cargo run --release -p apex-drive -- lap 3".into());
        lap.settle(false);
        let mut gate = Check::new("verify.perf-gate");
        gate.review.push("no baseline for this machine and track".into());
        gate.settle(false);
        Report::new("xtask verify", "cargo xtask verify --perf".into(), utc(0), 1.0, Value::Null, Provenance::default(), vec![lap, gate])
    }

    #[test]
    fn the_worst_check_decides() {
        let r = report();
        assert_eq!(r.checks[0].status, Status::Pass);
        assert_eq!(r.checks[1].status, Status::NeedsReview);
        assert_eq!(r.status, Status::NeedsReview);
        assert_eq!(Status::worst([Status::NeedsReview, Status::Fail, Status::Pass]), Status::Fail);
        assert_eq!((Status::Pass.exit_code(), Status::Fail.exit_code(), Status::NeedsReview.exit_code()), (0, 1, 3));
        let mut slow = Check::new("x");
        slow.metrics.push(Metric::judged("t", Some(130.0), "s", Threshold::at_most(121.94, Source::default())));
        slow.review.push("also unsure".into());
        slow.settle(false);
        assert_eq!(slow.status, Status::Fail, "a failure is not softened into a review");
        let mut unmeasured = Metric::judged("t", None, "s", Threshold::at_most(1.0, Source::default()));
        assert_eq!(unmeasured.status, Some(Status::Fail));
        unmeasured.value = Some(f64::NAN);
        assert!(!Threshold::at_most(1.0, Source::default()).holds(f64::NAN));
    }

    #[test]
    fn a_report_round_trips_and_the_parser_checks_the_schema() {
        let r = report();
        let back = Report::from_json(&r.to_json()).unwrap();
        assert_eq!(back.status, Status::NeedsReview);
        assert_eq!(back.checks[0].metrics[0].threshold.as_ref().unwrap().source.kind, SourceKind::Baseline);
        assert!(r.to_json().contains("\"needs_review\""));
        // Older readers' fields default; unknown fields are ignored.
        let mut v: Value = serde_json::from_str(&r.to_json()).unwrap();
        v["future_field"] = Value::from(1);
        v["checks"][0].as_object_mut().unwrap().remove("evidence");
        assert!(Report::from_json(&v.to_string()).is_ok());
        v["schema_version"] = Value::from(SCHEMA_VERSION + 1);
        assert!(Report::from_json(&v.to_string()).unwrap_err().contains("newer"));
        assert!(Report::from_json(r#"{"pass": true, "steps": []}"#).unwrap_err().contains("no `schema`"));
        let text = r.render();
        assert!(text.contains("NEEDS REVIEW") && text.contains("review: no baseline"), "{text}");
    }

    #[test]
    fn times_and_quoting() {
        assert_eq!(utc(0), "1970-01-01T00:00:00Z");
        assert_eq!(utc(1_795_309_500), "2026-11-22T01:05:00Z");
        assert_eq!(shell_join(&["cargo", "test", "-p", "apex-vehicle", "--", "a::b", "--exact"]), "cargo test -p apex-vehicle -- a::b --exact");
        assert_eq!(shell_join(&["--set", "a b"]), "--set 'a b'");
    }
}
