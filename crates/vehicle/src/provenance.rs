//! Where every number in a car's data files comes from (APE-370).
//!
//! A car's provenance file (`data/provenance/<car>.toml`, named after the
//! car file; not in `data/cars`, where every file is a car) gives each
//! numeric parameter of the car, tire and wheel files
//! a [`Kind`]: fixed by the class regulations, published for a real car,
//! inferred from those by stated arithmetic or physics, our estimate, or a
//! modelling choice that is no property of the real car. It also holds the
//! registry of sources the regulation, published and inferred values cite.
//!
//! [`audit`] walks every leaf of every listed file (a number, a boolean or
//! an array of them; strings are paths and labels, not parameters) and
//! resolves it to the entry whose key pattern matches it most specifically.
//! It reports a leaf no entry covers, an entry that resolves no leaf in a
//! file it names, two equally specific entries for one leaf, a regulation,
//! published or inferred entry that cites no known source, and an inline
//! tag in a data file (`# ... [est]` on the parameter's line or its table
//! header) that disagrees with the provenance file. `cargo test` runs it on
//! every car file that has a provenance file; `chassis-rig` prints
//! [`Audit::summary`].
//!
//! Key patterns are dotted paths whose segments match a table or key name,
//! or any one with `*`; a pattern matches a leaf when it matches the leaf's
//! leading segments, so `brakes.*.pad` covers every key under both axles'
//! pads. The most segments wins, then the fewest wildcards.

use serde::Deserialize;
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

/// Where a parameter's value comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Kind {
    /// Fixed by the class regulations.
    Reg,
    /// Published for a real car or its parts (manufacturer, datasheet,
    /// standard or a secondary listing).
    Pub,
    /// Worked out from regulation or published values by stated arithmetic
    /// or physics (a tire's radius from its size).
    Inf,
    /// Our estimate for the class: plausible, not measured.
    Est,
    /// Set for how the car drives (APE-385): tuned on the wheel or on
    /// what the sim does with it, its physical form kept, its value not
    /// measured or published. The single-seater ladder's made-up cars are
    /// tuned for feel.
    Feel,
    /// A modelling or numerical choice, not a property of the real car
    /// (sample spacing, solver elements, low-speed stabilising damping).
    Model,
}

impl Kind {
    pub const ALL: [Kind; 6] = [Kind::Reg, Kind::Pub, Kind::Inf, Kind::Est, Kind::Feel, Kind::Model];

    pub fn label(self) -> &'static str {
        match self {
            Kind::Reg => "reg",
            Kind::Pub => "pub",
            Kind::Inf => "inf",
            Kind::Est => "est",
            Kind::Feel => "feel",
            Kind::Model => "model",
        }
    }

    fn parse(s: &str) -> Option<Kind> {
        Kind::ALL.into_iter().find(|k| k.label() == s)
    }

    /// Whether a value of this kind must cite a source.
    pub fn needs_source(self) -> bool {
        matches!(self, Kind::Reg | Kind::Pub | Kind::Inf)
    }
}

/// One entry of the source registry.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Source {
    /// Short id the entries cite, `S1`, `S2`, ...
    pub id: String,
    pub title: String,
    pub url: String,
    /// regulation, manufacturer, builder (a race-engine or chassis
    /// builder's sheet or manual), datasheet, standard, reference or
    /// secondary.
    pub kind: String,
    /// How the source can be had (a public PDF, a web page, ...) and how
    /// far to trust it.
    pub access: String,
}

/// The provenance of the parameters one key pattern covers.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Entry {
    /// The data files (relative to the data directory) the pattern
    /// applies to.
    pub files: Vec<String>,
    /// Dotted key pattern, `*` for any one segment.
    pub key: String,
    pub kind: Kind,
    /// Ids from the source registry.
    #[serde(default)]
    pub sources: Vec<String>,
    pub note: String,
}

/// A car's provenance file.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Provenance {
    /// The car file it describes, relative to the data directory.
    pub car: String,
    /// Every data file it covers (the car file and the tire and wheel
    /// files it names).
    pub files: Vec<String>,
    #[serde(rename = "source")]
    pub sources: Vec<Source>,
    #[serde(rename = "param")]
    pub entries: Vec<Entry>,
}

/// The provenance file for `car_file` (both relative to the data
/// directory): `provenance/<the car file's name>`.
pub fn path_for(car_file: &str) -> String {
    let name = car_file.rsplit(['/', '\\']).next().unwrap_or(car_file);
    format!("provenance/{name}")
}

impl Provenance {
    /// Load `file` (relative to `data_dir`).
    pub fn load(data_dir: &Path, file: &str) -> Result<Self, String> {
        let p = data_dir.join(file);
        let text = fs::read_to_string(&p).map_err(|e| format!("reading {}: {e}", p.display()))?;
        toml::from_str(&text).map_err(|e| format!("{file}: {e}"))
    }

    /// The provenance file of `car_file`, if it has one.
    pub fn for_car(data_dir: &Path, car_file: &str) -> Option<Result<Self, String>> {
        let file = path_for(car_file);
        data_dir.join(&file).exists().then(|| Self::load(data_dir, &file))
    }

    pub fn source(&self, id: &str) -> Option<&Source> {
        self.sources.iter().find(|s| s.id == id)
    }
}

/// One parameter of a data file.
#[derive(Debug, Clone, PartialEq)]
pub struct Leaf {
    /// Relative to the data directory.
    pub file: String,
    /// Dotted key path.
    pub path: String,
    /// The value as written (arrays compact).
    pub value: String,
}

/// A leaf and the entry it resolved to.
#[derive(Debug, Clone)]
pub struct Resolved {
    pub leaf: Leaf,
    /// Index into [`Provenance::entries`].
    pub entry: usize,
}

/// The result of [`audit`].
#[derive(Debug, Clone)]
pub struct Audit {
    pub provenance: Provenance,
    /// Every leaf that resolved, in file order.
    pub resolved: Vec<Resolved>,
    /// What is wrong; empty when the provenance file is complete and
    /// consistent.
    pub problems: Vec<String>,
}

impl Audit {
    pub fn kind_of(&self, r: &Resolved) -> Kind {
        self.provenance.entries[r.entry].kind
    }

    /// Parameters per kind.
    pub fn counts(&self) -> BTreeMap<Kind, usize> {
        let mut counts: BTreeMap<Kind, usize> = Kind::ALL.iter().map(|k| (*k, 0)).collect();
        for r in &self.resolved {
            *counts.entry(self.kind_of(r)).or_default() += 1;
        }
        counts
    }

    /// One line of counts, then each sourced (reg, pub, inf) parameter with
    /// its value and sources, then the problems.
    pub fn summary(&self, provenance_file: &str) -> String {
        let counts = self.counts();
        let total: usize = counts.values().sum();
        let mut s = format!(
            "provenance ({provenance_file}): {total} parameters in {} files: {}",
            self.provenance.files.len(),
            Kind::ALL.iter().map(|k| format!("{} {}", counts[k], k.label())).collect::<Vec<_>>().join(", ")
        );
        for r in self.resolved.iter().filter(|r| self.kind_of(r).needs_source()) {
            let e = &self.provenance.entries[r.entry];
            let _ = write!(s, "\n  {:<3} {}: {} = {} ({}): {}", e.kind.label(), r.leaf.file, r.leaf.path, r.leaf.value, e.sources.join(", "), e.note);
        }
        for kind in [Kind::Est, Kind::Feel, Kind::Model] {
            let _ = write!(s, "\n  {} per table:", kind.label());
            for file in &self.provenance.files {
                let mut tables: BTreeMap<&str, usize> = BTreeMap::new();
                for r in self.resolved.iter().filter(|r| &r.leaf.file == file && self.kind_of(r) == kind) {
                    *tables.entry(r.leaf.path.split('.').next().unwrap_or_default()).or_default() += 1;
                }
                if !tables.is_empty() {
                    let list: Vec<_> = tables.iter().map(|(t, n)| format!("{t} {n}")).collect();
                    let _ = write!(s, "\n    {file}: {}", list.join(", "));
                }
            }
        }
        for p in &self.problems {
            let _ = write!(s, "\n  PROBLEM: {p}");
        }
        s
    }
}

/// Every parameter of one data file: numbers, booleans and arrays of them,
/// each array one leaf (arrays of inline tables, the tire's targets,
/// included). Strings are paths and labels, not parameters.
pub fn leaves(file: &str, text: &str) -> Result<Vec<Leaf>, String> {
    let table: toml::Table = text.parse().map_err(|e| format!("{file}: {e}"))?;
    let mut out = Vec::new();
    walk(file, "", &table, &mut out);
    Ok(out)
}

fn walk(file: &str, prefix: &str, table: &toml::Table, out: &mut Vec<Leaf>) {
    for (key, value) in table {
        let path = if prefix.is_empty() { key.clone() } else { format!("{prefix}.{key}") };
        match value {
            toml::Value::Table(t) => walk(file, &path, t, out),
            toml::Value::String(_) | toml::Value::Datetime(_) => {}
            toml::Value::Array(a) if a.iter().all(|v| v.is_str()) => {}
            v => out.push(Leaf { file: file.to_string(), path, value: compact(v) }),
        }
    }
}

fn compact(v: &toml::Value) -> String {
    let s = v.to_string();
    if s.len() > 60 { format!("{}...", &s[..s.floor_char_boundary(57)]) } else { s }
}

/// An inline provenance tag in a data file: on a parameter's line (it
/// covers that key, and every key of an inline table) or on a table
/// header (it covers that table's own keys, not its sub-tables).
#[derive(Debug, Clone, PartialEq)]
pub struct InlineTag {
    pub line: usize,
    /// The key path the line names.
    pub path: String,
    /// Whether it is a table header's tag.
    pub header: bool,
    pub kind: Kind,
}

/// The inline tags of a data file: the first `[reg`, `[pub`, `[inf`, `[est`
/// or `[model` (then `]`, `:`, `,` or a space) in a line's comment.
/// Comment-only lines are prose about the next lines and are not read.
pub fn inline_tags(text: &str) -> Vec<InlineTag> {
    let mut table = String::new();
    let mut out = Vec::new();
    for (i, raw) in text.lines().enumerate() {
        let (code, comment) = split_comment(raw);
        let code = code.trim();
        if code.is_empty() {
            continue;
        }
        let (path, header) = if let Some(h) = code.strip_prefix('[') {
            table = h.trim_start_matches('[').split(']').next().unwrap_or_default().trim().to_string();
            (table.clone(), true)
        } else if let Some((key, _)) = code.split_once('=') {
            let key = key.trim().trim_matches('"');
            (if table.is_empty() { key.to_string() } else { format!("{table}.{key}") }, false)
        } else {
            continue; // the continuation of a multi-line array
        };
        if let Some(kind) = comment.and_then(first_tag) {
            out.push(InlineTag { line: i + 1, path, header, kind });
        }
    }
    out
}

/// A line split at its first `#` outside a quoted string.
fn split_comment(line: &str) -> (&str, Option<&str>) {
    let mut quoted = false;
    for (i, c) in line.char_indices() {
        match c {
            '"' => quoted = !quoted,
            '#' if !quoted => return (&line[..i], Some(&line[i + 1..])),
            _ => {}
        }
    }
    (line, None)
}

fn first_tag(comment: &str) -> Option<Kind> {
    let mut rest = comment;
    while let Some(i) = rest.find('[') {
        rest = &rest[i + 1..];
        let word: String = rest.chars().take_while(|c| c.is_ascii_alphabetic()).collect();
        let after = rest[word.len()..].chars().next();
        if let Some(kind) = Kind::parse(&word)
            && matches!(after, Some(']' | ':' | ',' | ' '))
        {
            return Some(kind);
        }
    }
    None
}

/// Whether `pattern` matches the leading segments of `path`, and how
/// specifically: (segments, literal segments).
fn specificity(pattern: &str, path: &str) -> Option<(usize, usize)> {
    let pat: Vec<&str> = pattern.split('.').collect();
    let segs: Vec<&str> = path.split('.').collect();
    if pat.len() > segs.len() {
        return None;
    }
    let mut literal = 0;
    for (p, s) in pat.iter().zip(&segs) {
        if *p == "*" {
            continue;
        }
        if p != s {
            return None;
        }
        literal += 1;
    }
    Some((pat.len(), literal))
}

/// Check `provenance` against the data files under `data_dir`.
pub fn audit(data_dir: &Path, provenance: Provenance) -> Result<Audit, String> {
    let mut problems = Vec::new();
    let read = |rel: &str| -> Result<String, String> {
        let p: PathBuf = data_dir.join(rel);
        fs::read_to_string(&p).map_err(|e| format!("reading {}: {e}", p.display()))
    };

    // The files: the car and every tire and wheel file it names.
    let car_text = read(&provenance.car)?;
    let car: toml::Table = car_text.parse().map_err(|e| format!("{}: {e}", provenance.car))?;
    let mut named = vec![provenance.car.clone()];
    for axle in ["front", "rear"] {
        for part in ["tire", "wheel"] {
            if let Some(f) = car.get(axle).and_then(|a| a.get(part)).and_then(|v| v.as_str())
                && !named.iter().any(|n| n == f)
            {
                named.push(f.to_string());
            }
        }
    }
    for f in &named {
        if !provenance.files.contains(f) {
            problems.push(format!("{f}: named by the car but not in the provenance file's files"));
        }
    }

    // Sources: unique ids, every cited one known.
    let mut ids = std::collections::HashSet::new();
    for s in &provenance.sources {
        if !ids.insert(s.id.as_str()) {
            problems.push(format!("source {} is listed twice", s.id));
        }
    }
    for (i, e) in provenance.entries.iter().enumerate() {
        let what = format!("entry {} ({} in {})", i + 1, e.key, e.files.join(", "));
        for id in &e.sources {
            if provenance.source(id).is_none() {
                problems.push(format!("{what}: cites unknown source {id}"));
            }
        }
        if e.kind.needs_source() && e.sources.is_empty() {
            problems.push(format!("{what}: {} needs a source", e.kind.label()));
        }
        for f in &e.files {
            if !provenance.files.contains(f) {
                problems.push(format!("{what}: {f} is not in the provenance file's files"));
            }
        }
    }

    let mut resolved = Vec::new();
    let mut wins = vec![std::collections::HashSet::<&str>::new(); provenance.entries.len()];
    for file in &provenance.files {
        let text = read(file)?;
        let file_leaves = leaves(file, &text)?;
        let mut kinds: Vec<(String, Kind)> = Vec::new();
        for leaf in file_leaves {
            let mut best: Option<((usize, usize), usize)> = None;
            let mut tie = None;
            for (i, e) in provenance.entries.iter().enumerate() {
                if !e.files.iter().any(|f| f == file) {
                    continue;
                }
                let Some(spec) = specificity(&e.key, &leaf.path) else { continue };
                match best {
                    Some((b, _)) if spec < b => {}
                    Some((b, j)) if spec == b => tie = Some((j, i, spec)),
                    _ => {
                        best = Some((spec, i));
                        tie = None;
                    }
                }
            }
            match (best, tie) {
                (None, _) => problems.push(format!("{file}: {} has no provenance entry", leaf.path)),
                (Some((spec, _)), Some((a, b, tspec))) if tspec == spec => problems.push(format!(
                    "{file}: {} is covered equally by {:?} and {:?}",
                    leaf.path, provenance.entries[a].key, provenance.entries[b].key
                )),
                (Some((_, i)), _) => {
                    wins[i].insert(file.as_str());
                    kinds.push((leaf.path.clone(), provenance.entries[i].kind));
                    resolved.push(Resolved { leaf, entry: i });
                }
            }
        }
        // Inline tags must agree.
        for tag in inline_tags(&text) {
            for (path, kind) in &kinds {
                let covered = if tag.header {
                    path.rsplit_once('.').is_some_and(|(parent, _)| parent == tag.path)
                } else {
                    path == &tag.path || path.starts_with(&format!("{}.", tag.path))
                };
                if covered && *kind != tag.kind {
                    problems.push(format!(
                        "{file}:{}: tagged [{}] but the provenance file says {} for {path}",
                        tag.line,
                        tag.kind.label(),
                        kind.label()
                    ));
                }
            }
        }
    }
    for (i, e) in provenance.entries.iter().enumerate() {
        for f in &e.files {
            if !wins[i].contains(f.as_str()) {
                problems.push(format!("entry {} ({}): resolves no parameter of {f}", i + 1, e.key));
            }
        }
    }
    Ok(Audit { provenance, resolved, problems })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn data_dir() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data")
    }

    /// Every car file with a provenance file passes its audit, and every
    /// car file has one.
    #[test]
    fn every_car_is_fully_sourced() {
        let dir = data_dir().join("cars");
        let mut cars = 0;
        for entry in fs::read_dir(&dir).unwrap() {
            let name = entry.unwrap().file_name().into_string().unwrap();
            if !name.ends_with(".toml") {
                continue;
            }
            cars += 1;
            let car = format!("cars/{name}");
            let p = Provenance::for_car(&data_dir(), &car).unwrap_or_else(|| panic!("{car} has no {}", path_for(&car))).unwrap();
            assert_eq!(p.car, car);
            let a = audit(&data_dir(), p).unwrap();
            assert!(a.problems.is_empty(), "{}", a.summary(&path_for(&car)));
            assert!(a.resolved.len() > 100, "{car}: only {} parameters", a.resolved.len());
        }
        assert!(cars > 0);
    }

    #[test]
    fn leaves_skip_strings_and_keep_arrays_whole() {
        let l = leaves("f", "a = 1\nb = \"x\"\n[t]\nc = [1.0, 2.0]\nd = { e = true, f = \"y\" }\ng = [\"p\", \"q\"]\n").unwrap();
        let paths: Vec<_> = l.iter().map(|l| l.path.as_str()).collect();
        assert_eq!(paths, ["a", "t.c", "t.d.e"]);
    }

    #[test]
    fn inline_tags_read_comments_only() {
        let text = "x = 1 # m [est]\n# prose [reg]\n[t] # all [pub: S4]\ny = { a = 1 } # [inf], from S1\nz = [\n 1, # [est]\n]\nw = \"[reg] in a string\" # none\nv = 2 # [estimate] is no tag\n";
        let tags = inline_tags(text);
        let got: Vec<_> = tags.iter().map(|t| (t.path.as_str(), t.header, t.kind)).collect();
        assert_eq!(got, [("x", false, Kind::Est), ("t", true, Kind::Pub), ("t.y", false, Kind::Inf)]);
    }

    #[test]
    fn most_specific_pattern_wins() {
        assert_eq!(specificity("brakes", "brakes.front.disc.emissivity"), Some((1, 1)));
        assert_eq!(specificity("brakes.*.disc", "brakes.front.disc.emissivity"), Some((3, 2)));
        assert_eq!(specificity("brakes.front.disc", "brakes.front.disc.emissivity"), Some((3, 3)));
        assert_eq!(specificity("brakes.rear", "brakes.front.disc.emissivity"), None);
        assert_eq!(specificity("a.b.c", "a.b"), None);
    }

    /// The audit catches each kind of fault.
    #[test]
    fn audit_reports_faults() {
        let dir = std::env::temp_dir().join(format!("apex-provenance-{}", std::process::id()));
        fs::create_dir_all(dir.join("cars")).unwrap();
        fs::write(dir.join("cars/c.toml"), "a = 1 # [est]\nb = 2 # [reg]\n[t]\nc = 3\nd = 4\n").unwrap();
        let p: Provenance = toml::from_str(
            r#"
            car = "cars/c.toml"
            files = ["cars/c.toml"]
            [[source]]
            id = "S1"
            title = "t"
            url = "u"
            kind = "regulation"
            access = "a"
            [[param]]
            files = ["cars/c.toml"]
            key = "a"
            kind = "reg"
            sources = ["S1"]
            note = "inline says est"
            [[param]]
            files = ["cars/c.toml"]
            key = "b"
            kind = "pub"
            note = "no source"
            [[param]]
            files = ["cars/c.toml"]
            key = "t.c"
            kind = "est"
            sources = ["S9"]
            note = "unknown source"
            [[param]]
            files = ["cars/c.toml"]
            key = "zz"
            kind = "est"
            note = "matches nothing"
            "#,
        )
        .unwrap();
        let a = audit(&dir, p).unwrap();
        let all = a.problems.join("\n");
        for want in ["tagged [est] but the provenance file says reg for a", "pub needs a source", "unknown source S9", "t.d has no provenance entry", "(zz): resolves no parameter", "tagged [reg] but the provenance file says pub for b"] {
            assert!(all.contains(want), "missing {want:?} in:\n{all}");
        }
        assert_eq!(a.problems.len(), 6, "{all}");
        let _ = fs::remove_dir_all(&dir);
    }
}
