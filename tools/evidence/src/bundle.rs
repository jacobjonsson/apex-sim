//! Evidence bundles (APE-331): one directory per run holding everything
//! needed to judge and reproduce it.
//!
//! ```text
//! out/evidence/
//!   latest                         the newest bundle's id
//!   <id>/                          verify-20261117T011710Z-e6733be-dirty-1a2b3c4d
//!     manifest.json                the report, its paths relative to here
//!     report.txt                   the same for people (`Report::render`)
//!     files/<check id>/<name>      each check's evidence, copied
//!     inputs/worktree.diff         `git diff HEAD --binary`: the uncommitted changes
//!     inputs/untracked/<path>      untracked files (up to UNTRACKED_LIMIT in all)
//! ```
//!
//! Every artifact carries its SHA-256 and size, so a reference to it
//! (`sha256:<hex>`) holds wherever the bundle is copied, and the
//! manifest's own digest (over everything but the `bundle` block, which
//! records it) names the bundle's content: the id ends in its first eight
//! hex digits. [`check`] re-hashes a bundle against its manifest.
//!
//! The manifest's `reproduce` block says how to rebuild the tree (the
//! commit, then the diff and the untracked files), and each check's
//! `rerun` reruns it there. Old bundles go: the newest `keep` of a tool
//! stay (`APEX_EVIDENCE_KEEP`, default [`DEFAULT_KEEP`]; a preview's shots
//! are some 160 MB).

use crate::{Artifact, BundleInfo, Report, Reproduce, sha256, slash};
use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

/// Bundles kept per tool when `APEX_EVIDENCE_KEEP` does not say.
pub const DEFAULT_KEEP: usize = 5;
/// Untracked files are copied up to this many bytes in all [B]; past it
/// they are listed by name.
pub const UNTRACKED_LIMIT: u64 = 20 << 20;

/// How many bundles of a tool to keep.
pub fn keep() -> usize {
    std::env::var("APEX_EVIDENCE_KEEP").ok().and_then(|v| v.parse().ok()).filter(|&n| n >= 1).unwrap_or(DEFAULT_KEEP)
}

/// A file or directory name made of safe characters.
fn safe(s: &str) -> String {
    let t: String = s.chars().map(|c| if c.is_ascii_alphanumeric() || "-_.+".contains(c) { c } else { '_' }).collect();
    t.chars().take(120).collect()
}

/// Bundle `report` under `out` (relative paths in it resolve against
/// `root`, the workspace): copy and hash its evidence, add the
/// uncommitted changes, write the manifest and `out/latest`, prune old
/// bundles of the same tool. `report` gets the hashes and the bundle's
/// id; the manifest (paths relative to the bundle) is returned with its
/// directory.
pub fn write(report: &mut Report, root: &Path, out: &Path, prefix: &str, keep: usize) -> Result<(Report, PathBuf), String> {
    let nanos = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_nanos());
    let tmp = out.join(format!(".tmp-{}-{nanos}", std::process::id()));
    let result = fill(report, root, &tmp).and_then(|mut manifest| {
        let digest = digest(&manifest);
        let stamp: String = report.started_utc.chars().filter(|c| c.is_ascii_alphanumeric()).collect();
        let dirty = if report.provenance.dirty { "-dirty" } else { "" };
        let id = format!("{prefix}-{stamp}-{}{dirty}-{}", report.provenance.short_commit(), &digest[..8]);
        let dir = out.join(&id);
        let info = BundleInfo { id: id.clone(), digest, dir: Some(slash(&dir)) };
        manifest.bundle = Some(info.clone());
        fs::write(tmp.join("manifest.json"), manifest.to_json()).map_err(|e| format!("manifest: {e}"))?;
        fs::write(tmp.join("report.txt"), manifest.render()).map_err(|e| format!("report.txt: {e}"))?;
        if dir.exists() {
            fs::remove_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        }
        fs::rename(&tmp, &dir).map_err(|e| format!("{} -> {}: {e}", tmp.display(), dir.display()))?;
        fs::write(out.join("latest"), format!("{id}\n")).map_err(|e| format!("latest: {e}"))?;
        report.bundle = Some(info);
        prune(out, prefix, keep, &id);
        Ok((manifest, dir))
    });
    if tmp.exists() {
        let _ = fs::remove_dir_all(&tmp);
    }
    result
}

/// The manifest's digest: SHA-256 of its compact JSON without the
/// `bundle` block.
pub fn digest(manifest: &Report) -> String {
    let mut m = manifest.clone();
    m.bundle = None;
    sha256::of_bytes(serde_json::to_string(&m).unwrap_or_default().as_bytes())
}

/// Copy the evidence and the inputs into `dir`; the manifest.
fn fill(report: &mut Report, root: &Path, dir: &Path) -> Result<Report, String> {
    fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let mut manifest = report.clone();
    // A file shared by several checks (the test log) is copied once.
    let mut copied: HashMap<String, (String, String, u64)> = HashMap::new();
    let mut taken: HashMap<String, usize> = HashMap::new();
    for (c, check) in report.checks.iter_mut().enumerate() {
        for (a, art) in check.evidence.iter_mut().enumerate() {
            let src = root.join(&art.path);
            let entry = match copied.get(&art.path) {
                Some(e) => Some(e.clone()),
                None if src.is_file() => {
                    let name = safe(src.file_name().map(|n| n.to_string_lossy().to_string()).as_deref().unwrap_or("file"));
                    let mut rel = format!("files/{}/{name}", safe(&check.id));
                    let n = taken.entry(rel.clone()).or_insert(0);
                    *n += 1;
                    if *n > 1 {
                        rel = format!("files/{}/{}-{name}", safe(&check.id), *n);
                    }
                    let dest = dir.join(&rel);
                    if let Some(p) = dest.parent() {
                        fs::create_dir_all(p).map_err(|e| format!("{}: {e}", p.display()))?;
                    }
                    fs::copy(&src, &dest).map_err(|e| format!("{} -> {}: {e}", src.display(), dest.display()))?;
                    let (hash, bytes) = sha256::of_file(&dest).map_err(|e| format!("{}: {e}", dest.display()))?;
                    let e = (rel, hash, bytes);
                    copied.insert(art.path.clone(), e.clone());
                    Some(e)
                }
                None => None,
            };
            let m = &mut manifest.checks[c].evidence[a];
            m.source = Some(art.path.clone());
            match entry {
                Some((rel, hash, bytes)) => {
                    art.sha256 = Some(hash.clone());
                    art.bytes = Some(bytes);
                    m.path = rel;
                    m.sha256 = Some(hash);
                    m.bytes = Some(bytes);
                }
                // Not there (a step that did not get far): kept, unhashed.
                None => {
                    m.sha256 = None;
                    m.bytes = None;
                }
            }
        }
    }
    manifest.reproduce = Some(inputs(report, root, dir)?);
    report.reproduce = manifest.reproduce.clone();
    Ok(manifest)
}

/// The uncommitted changes, and the steps that rebuild the tree.
fn inputs(report: &Report, root: &Path, dir: &Path) -> Result<Reproduce, String> {
    let git = |args: &[&str]| Command::new("git").current_dir(root).args(args).output().ok().filter(|o| o.status.success()).map(|o| o.stdout);
    let mut r = Reproduce { commit: report.provenance.commit.clone(), ..Reproduce::default() };
    let abs = std::path::absolute(root).unwrap_or_else(|_| root.to_path_buf());
    // `<bundle>`: the bundle's directory (`dir` is a temporary one until
    // the digest names it).
    let at = |rel: &str| format!("<bundle>/{rel}");
    let Some(commit) = &r.commit else {
        r.steps.push("not a git checkout: the tree cannot be rebuilt from this bundle".into());
        return Ok(r);
    };
    r.steps.push(format!("git worktree add --detach <dir> {commit}   # then work in <dir>"));
    if let Some(diff) = git(&["diff", "HEAD", "--binary"]).filter(|d| !d.is_empty()) {
        let rel = "inputs/worktree.diff";
        fs::create_dir_all(dir.join("inputs")).map_err(|e| e.to_string())?;
        fs::write(dir.join(rel), &diff).map_err(|e| format!("{rel}: {e}"))?;
        r.diff = Some(Artifact { role: "diff".into(), path: rel.into(), sha256: Some(sha256::of_bytes(&diff)), bytes: Some(diff.len() as u64), source: Some("git diff HEAD --binary".into()) });
        r.steps.push(format!("git apply --binary {}", at(rel)));
    }
    let untracked = git(&["ls-files", "--others", "--exclude-standard", "-z"]).unwrap_or_default();
    let mut total = 0u64;
    for name in untracked.split(|&b| b == 0).filter(|n| !n.is_empty()).map(|n| String::from_utf8_lossy(n).to_string()) {
        let src = root.join(&name);
        let size = fs::metadata(&src).map_or(u64::MAX, |m| m.len());
        if total.saturating_add(size) > UNTRACKED_LIMIT {
            r.untracked_not_copied.push(name);
            continue;
        }
        total += size;
        let rel = format!("inputs/untracked/{name}");
        let dest = dir.join(&rel);
        if let Some(p) = dest.parent() {
            fs::create_dir_all(p).map_err(|e| format!("{}: {e}", p.display()))?;
        }
        fs::copy(&src, &dest).map_err(|e| format!("{name}: {e}"))?;
        let (hash, bytes) = sha256::of_file(&dest).map_err(|e| format!("{rel}: {e}"))?;
        r.untracked.push(Artifact { role: "untracked".into(), path: rel, sha256: Some(hash), bytes: Some(bytes), source: Some(name) });
    }
    if !r.untracked.is_empty() {
        r.steps.push(format!("copy {} over <dir> (the untracked files, at their paths)", at("inputs/untracked/*")));
    }
    if !r.untracked_not_copied.is_empty() {
        r.steps.push(format!("{} untracked files too big to copy (listed in untracked_not_copied): bring them from {}", r.untracked_not_copied.len(), slash(&abs)));
    }
    r.steps.push("then each failing check's `rerun`, from <dir>".into());
    Ok(r)
}

/// Remove `prefix`'s bundles in `out` past the newest `keep` (ids sort by
/// time), never `current`.
fn prune(out: &Path, prefix: &str, keep: usize, current: &str) {
    let Ok(entries) = fs::read_dir(out) else { return };
    let mut ids: Vec<String> = entries
        .flatten()
        .filter(|e| e.path().join("manifest.json").is_file())
        .map(|e| e.file_name().to_string_lossy().to_string())
        .filter(|n| n.strip_prefix(prefix).is_some_and(|r| r.starts_with('-')))
        .collect();
    ids.sort_unstable_by(|a, b| b.cmp(a));
    for id in ids.into_iter().skip(keep).filter(|id| id != current) {
        let _ = fs::remove_dir_all(out.join(id));
    }
}

/// Check a bundle against its manifest: every artifact there with the
/// size and hash recorded, and the manifest's digest. The problems found
/// (none: intact).
pub fn check(dir: &Path) -> Result<Vec<String>, String> {
    let (manifest, _) = Report::read(&dir.join("manifest.json"))?;
    let mut problems = Vec::new();
    match &manifest.bundle {
        Some(b) if b.digest != digest(&manifest) => problems.push("the manifest was changed after bundling (digest differs)".into()),
        Some(_) => {}
        None => problems.push("no bundle block: not a bundle's manifest".into()),
    }
    let reproduce = manifest.reproduce.iter().flat_map(|r| r.diff.iter().chain(r.untracked.iter()));
    let all = manifest.checks.iter().flat_map(|c| c.evidence.iter().map(move |a| (c.id.as_str(), a))).chain(reproduce.map(|a| ("reproduce", a)));
    for (id, a) in all {
        let Some(want) = &a.sha256 else {
            problems.push(format!("{id}: {} was not there to bundle ({})", a.path, a.source.as_deref().unwrap_or("?")));
            continue;
        };
        match sha256::of_file(&dir.join(&a.path)) {
            Ok((h, _)) if &h == want => {}
            Ok(_) => problems.push(format!("{id}: {} changed since bundling", a.path)),
            Err(e) => problems.push(format!("{id}: {}: {e}", a.path)),
        }
    }
    Ok(problems)
}

/// The newest bundle in `out` (`out/latest`).
pub fn latest(out: &Path) -> Option<PathBuf> {
    let id = fs::read_to_string(out.join("latest")).ok()?;
    let dir = out.join(id.trim());
    dir.join("manifest.json").is_file().then_some(dir)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Check, Provenance, Status};

    fn tempdir(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("apex-evidence-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&d);
        fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn a_bundle_holds_its_evidence_hashed_and_notices_tampering() {
        let root = tempdir("bundle");
        fs::create_dir_all(root.join("logs")).unwrap();
        fs::write(root.join("logs/lap.log"), "lap 1 57.1 s\n").unwrap();
        let mut a = Check::new("verify.lap");
        a.evidence = vec![Artifact::new("log", "logs/lap.log"), Artifact::new("replay", "logs/missing.replay")];
        a.settle(true);
        let mut b = Check::new("test.apex-x.t");
        b.evidence = vec![Artifact::new("log", "logs/lap.log")];
        b.settle(false);
        let mut report = Report::new("xtask verify", "cargo xtask verify".into(), "2026-11-17T01:05:00Z".into(), 1.0, serde_json::Value::Null, Provenance::default(), vec![a, b]);
        let out = root.join("evidence");
        let (manifest, dir) = write(&mut report, &root, &out, "verify", 2).unwrap();
        let id = &manifest.bundle.as_ref().unwrap().id;
        assert!(id.starts_with("verify-20261117T010500Z-nogit-"), "{id}");
        assert_eq!(latest(&out).unwrap(), dir);
        let lap = &manifest.checks[0].evidence[0];
        assert_eq!(lap.path, "files/verify.lap/lap.log");
        assert_eq!(lap.sha256.as_deref(), Some(sha256::of_bytes(b"lap 1 57.1 s\n").as_str()));
        assert_eq!(report.checks[0].evidence[0].sha256, lap.sha256, "the report gets the hashes too");
        assert_eq!(report.checks[0].evidence[0].path, "logs/lap.log", "and keeps its own paths");
        // Copied once, shared.
        assert_eq!(manifest.checks[1].evidence[0].path, lap.path);
        let back = Report::read(&dir).unwrap().0;
        assert_eq!(back.status, Status::Fail);
        let problems = check(&dir).unwrap();
        assert_eq!(problems.len(), 1, "{problems:?}");
        assert!(problems[0].contains("missing.replay"));
        fs::write(dir.join("files/verify.lap/lap.log"), "lap 1 50.0 s\n").unwrap();
        assert!(check(&dir).unwrap().iter().any(|p| p.contains("changed since bundling")));
        // Pruned to the newest two.
        for k in 0..3 {
            report.started_utc = format!("2026-11-17T01:0{}:00Z", 6 + k);
            write(&mut report, &root, &out, "verify", 2).unwrap();
        }
        let left = fs::read_dir(&out).unwrap().flatten().filter(|e| e.path().is_dir()).count();
        assert_eq!(left, 2);
        let _ = fs::remove_dir_all(&root);
    }
}
