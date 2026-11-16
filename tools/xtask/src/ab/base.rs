//! The base side of an A/B: a commit's tree, built once and cached.
//!
//! Each base is a plain copy of the commit's files (no `.git`), written
//! with git's own `read-tree` / `checkout-index` through a private index,
//! so the repository's index, branches and worktree list are never
//! touched. It lives outside every checkout, in one cache per machine:
//! `%LOCALAPPDATA%\apex-sim\ab\<sha10>` (or `APEX_AB_DIR`), shared by all
//! worktrees, so `main` is built once however many agents compare
//! against it, and the paths stay short (Windows' 260-character limit
//! bit agent worktrees nested under `.claude/worktrees/` before). Its
//! build goes to its own `target/` beside the tree; `.ab/` holds the
//! markers: `sha` (the tree is complete), `built-<profile>.json` (the
//! binaries, once built) and `last-used`.
//!
//! A tree never changes once written, so a built marker whose binaries
//! still exist means up to date: no cargo at all on a cached run. Untracked
//! data the working tree reads (`data/raw`: textures, HDRIs) is linked
//! into the base as a directory junction, so both sides render with the
//! same files. `--clean` removes every cached base; otherwise bases unused
//! for two days are removed when more than four are cached.

use serde_json::{Value, json};
use std::collections::BTreeMap;
use std::fs::{self, File};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, SystemTime};

/// How many bases to keep before removing the least recently used.
const KEEP: usize = 4;
/// ... and only those unused for this long.
const STALE: Duration = Duration::from_secs(2 * 24 * 3600);

/// The cache's directory: `APEX_AB_DIR`, else `%LOCALAPPDATA%\apex-sim\ab`
/// (`~/.cache/apex-sim/ab` elsewhere).
pub(crate) fn cache_root() -> PathBuf {
    if let Some(d) = std::env::var_os("APEX_AB_DIR").filter(|d| !d.is_empty()) {
        return PathBuf::from(d);
    }
    if let Some(d) = std::env::var_os("LOCALAPPDATA").filter(|d| !d.is_empty()) {
        return Path::new(&d).join("apex-sim").join("ab");
    }
    match std::env::var_os("HOME") {
        Some(h) => Path::new(&h).join(".cache").join("apex-sim").join("ab"),
        None => PathBuf::from("out/ab/base"),
    }
}

/// A base's directory name: the commit's first ten hex digits.
pub(crate) fn dir_name(sha: &str) -> String {
    sha.chars().take(10).collect()
}

fn git(args: &[&str]) -> Result<String, String> {
    let out = Command::new("git").args(args).stdin(Stdio::null()).output().map_err(|e| format!("cannot run git: {e}"))?;
    if out.status.success() {
        Ok(String::from_utf8_lossy(&out.stdout).trim().to_string())
    } else {
        Err(String::from_utf8_lossy(&out.stderr).trim().to_string())
    }
}

/// `r` as a full commit sha.
pub(crate) fn resolve(r: &str) -> Result<String, String> {
    if r.starts_with('-') {
        return Err(format!("{r:?} is not a git ref"));
    }
    git(&["rev-parse", "--verify", "--quiet", &format!("{r}^{{commit}}")])
        .ok()
        .filter(|s| s.len() >= 40)
        .ok_or_else(|| format!("no commit {r:?} here (a branch, tag or sha; `git fetch` it first if it is only on the remote)"))
}

/// A base's tree in the cache, written now unless it already was.
#[derive(Debug, Clone)]
pub(crate) struct Tree {
    pub(crate) dir: PathBuf,
    /// Written by this run (else it was cached).
    pub(crate) fresh: bool,
}

fn marker(dir: &Path, name: &str) -> PathBuf {
    dir.join(".ab").join(name)
}

/// The tree of commit `sha` under `root`, written there first if it is
/// missing (into a temporary directory renamed into place when complete,
/// so another run sharing the cache never sees half a tree).
pub(crate) fn materialize(root: &Path, sha: &str) -> Result<Tree, String> {
    let dir = root.join(dir_name(sha));
    if fs::read_to_string(marker(&dir, "sha")).is_ok_and(|s| s.trim() == sha) {
        touch(&dir);
        return Ok(Tree { dir, fresh: false });
    }
    if dir.exists() {
        // Half written (killed) or another commit with the same prefix.
        remove(&dir)?;
    }
    fs::create_dir_all(root).map_err(|e| format!("{}: {e}", root.display()))?;
    let tmp = root.join(format!("{}.tmp{}", dir_name(sha), std::process::id()));
    let _ = remove(&tmp);
    fs::create_dir_all(tmp.join(".ab")).map_err(|e| format!("{}: {e}", tmp.display()))?;
    let index = marker(&tmp, "index");
    let index_s = index.to_string_lossy().to_string();
    let tmp_s = tmp.to_string_lossy().to_string();
    let run = |args: &[&str]| -> Result<(), String> {
        let out = Command::new("git").env("GIT_INDEX_FILE", &index_s).args(args).stdin(Stdio::null()).output().map_err(|e| format!("cannot run git: {e}"))?;
        if out.status.success() { Ok(()) } else { Err(format!("git {}: {}", args.join(" "), String::from_utf8_lossy(&out.stderr).trim())) }
    };
    // A private index: the repository's own is not touched.
    run(&["read-tree", sha])?;
    run(&["--work-tree", &tmp_s, "checkout-index", "--all", "--force"])?;
    let _ = fs::remove_file(&index);
    fs::write(marker(&tmp, "sha"), format!("{sha}\n")).map_err(|e| e.to_string())?;
    touch(&tmp);
    if let Err(e) = fs::rename(&tmp, &dir) {
        // Another run wrote it meanwhile: use theirs.
        let _ = remove(&tmp);
        if !fs::read_to_string(marker(&dir, "sha")).is_ok_and(|s| s.trim() == sha) {
            return Err(format!("cannot move the base tree into {}: {e}", dir.display()));
        }
        return Ok(Tree { dir, fresh: false });
    }
    Ok(Tree { dir, fresh: true })
}

/// Marks a base as just used.
fn touch(dir: &Path) {
    let _ = fs::write(marker(dir, "last-used"), "");
}

/// A built binary: package, binary name.
pub(crate) type Bin = (&'static str, &'static str);

/// The binaries of `profile` the marker lists, if every one in `bins` is
/// there and exists.
pub(crate) fn cached(dir: &Path, profile: &str, bins: &[Bin]) -> Option<BTreeMap<String, PathBuf>> {
    let text = fs::read_to_string(marker(dir, &format!("built-{profile}.json"))).ok()?;
    let v: Value = serde_json::from_str(&text).ok()?;
    let mut out = BTreeMap::new();
    for (_, bin) in bins {
        let path = PathBuf::from(v[bin].as_str()?);
        if !path.exists() {
            return None;
        }
        out.insert((*bin).to_string(), path);
    }
    Some(out)
}

fn record(dir: &Path, profile: &str, built: &BTreeMap<String, PathBuf>) {
    let path = marker(dir, &format!("built-{profile}.json"));
    let mut v: Value = fs::read_to_string(&path).ok().and_then(|t| serde_json::from_str(&t).ok()).unwrap_or_else(|| json!({}));
    for (bin, exe) in built {
        v[bin] = json!(exe.display().to_string());
    }
    let _ = fs::write(path, serde_json::to_string_pretty(&v).unwrap_or_default());
}

/// Whether the tree at `dir` has package `pkg` (an older commit may not).
pub(crate) fn has_package(dir: &Path, pkg: &str) -> bool {
    let wanted = format!("name = \"{pkg}\"");
    ["tools", "crates"].iter().any(|d| {
        fs::read_dir(dir.join(d)).into_iter().flatten().flatten().any(|e| fs::read_to_string(e.path().join("Cargo.toml")).is_ok_and(|t| t.lines().any(|l| l.trim() == wanted)))
    })
}

/// `cargo build --profile PROFILE -p ...` in `dir`, its output into
/// `log`; where each binary landed. `target`: a target directory of its
/// own (the base's), else the checkout's.
pub(crate) fn build(dir: &Path, target: Option<&Path>, profile: &str, bins: &[Bin], log: &Path) -> Result<BTreeMap<String, PathBuf>, String> {
    let mut cmd = crate::cargo();
    cmd.current_dir(dir).args(["build", "--profile", profile, "--message-format=json-render-diagnostics"]);
    let mut pkgs: Vec<&str> = bins.iter().map(|b| b.0).collect();
    pkgs.dedup();
    for p in pkgs {
        cmd.args(["-p", p]);
    }
    if let Some(t) = target {
        cmd.env("CARGO_TARGET_DIR", t);
    }
    let err = File::create(log).map_err(|e| format!("{}: {e}", log.display()))?;
    let out = cmd.stdin(Stdio::null()).stderr(err).output().map_err(|e| format!("cannot run cargo: {e}"))?;
    let mut built = BTreeMap::new();
    for m in String::from_utf8_lossy(&out.stdout).lines().filter_map(|l| serde_json::from_str::<Value>(l).ok()) {
        if m["reason"] == "compiler-artifact"
            && let (Some(name), Some(exe)) = (m["target"]["name"].as_str(), m["executable"].as_str())
            && bins.iter().any(|b| b.1 == name)
        {
            built.insert(name.to_string(), PathBuf::from(exe));
        }
    }
    if !out.status.success() {
        let lines: Vec<String> = crate::read_log(&log.to_string_lossy());
        let d = crate::diagnostics(&lines, 30);
        return Err(format!("cargo build failed in {} (log {}):\n{}", dir.display(), log.display(), if d.is_empty() { crate::tail(&lines, 15) } else { d }));
    }
    if let Some(missing) = bins.iter().find(|b| !built.contains_key(b.1)) {
        return Err(format!("cargo built no {} (log {})", missing.1, log.display()));
    }
    Ok(built)
}

/// The base's binaries: from the marker when built before, else built
/// now (and recorded). True when this run built them.
pub(crate) fn build_base(tree: &Tree, profile: &str, bins: &[Bin], log: &Path) -> Result<(BTreeMap<String, PathBuf>, bool), String> {
    if let Some(b) = cached(&tree.dir, profile, bins) {
        let _ = fs::write(log, "cached: built before, the tree has not changed\n");
        return Ok((b, false));
    }
    let built = build(&tree.dir, Some(&tree.dir.join("target")), profile, bins, log)?;
    record(&tree.dir, profile, &built);
    Ok((built, true))
}

/// The untracked data the working tree's runs read (`data/raw`), linked
/// into the base so both render with the same files; a link left from a
/// tree that has none is removed.
pub(crate) fn link_untracked(tree: &Path, now_root: &Path) -> Result<Option<String>, String> {
    let link = tree.join("data").join("raw");
    let target = now_root.join("data").join("raw");
    let is_link = fs::symlink_metadata(&link).is_ok_and(|m| m.file_type().is_symlink());
    if is_link {
        let same = fs::read_link(&link).is_ok_and(|t| same_path(&t, &target));
        if same && target.exists() {
            return Ok(Some(format!("data/raw linked to {}", target.display())));
        }
        unlink(&link)?;
    } else if link.exists() {
        // A real directory (the commit tracks data/raw): leave it.
        return Ok(None);
    }
    if !target.exists() {
        return Ok(None);
    }
    let made = if cfg!(windows) {
        // A junction: no admin rights or developer mode needed.
        Command::new("cmd").args(["/C", "mklink", "/J"]).arg(&link).arg(&target).stdout(Stdio::null()).stderr(Stdio::piped()).status().map(|s| s.success()).unwrap_or(false)
    } else {
        symlink_dir(&target, &link)
    };
    if made { Ok(Some(format!("data/raw linked to {}", target.display()))) } else { Err(format!("could not link {} to {}", link.display(), target.display())) }
}

#[cfg(unix)]
fn symlink_dir(target: &Path, link: &Path) -> bool {
    std::os::unix::fs::symlink(target, link).is_ok()
}

#[cfg(not(unix))]
fn symlink_dir(_: &Path, _: &Path) -> bool {
    false
}

fn same_path(a: &Path, b: &Path) -> bool {
    let norm = |p: &Path| p.to_string_lossy().trim_start_matches(r"\\?\").replace('/', "\\").trim_end_matches('\\').to_lowercase();
    norm(a) == norm(b)
}

/// Removes a link (junction or symlink), never what it points to.
fn unlink(link: &Path) -> Result<(), String> {
    fs::remove_dir(link).or_else(|_| fs::remove_file(link)).map_err(|e| format!("cannot remove the link {}: {e}", link.display()))
}

/// Removes a base directory: its data link first, then the rest.
fn remove(dir: &Path) -> Result<(), String> {
    if !dir.exists() {
        return Ok(());
    }
    let link = dir.join("data").join("raw");
    if fs::symlink_metadata(&link).is_ok_and(|m| m.file_type().is_symlink()) {
        unlink(&link)?;
    }
    fs::remove_dir_all(dir).map_err(|e| format!("cannot remove {}: {e}", dir.display()))
}

/// The bases in the cache: (directory name, time since last used).
fn bases(root: &Path) -> Vec<(String, Duration)> {
    let now = SystemTime::now();
    fs::read_dir(root)
        .into_iter()
        .flatten()
        .flatten()
        .filter(|e| e.path().is_dir())
        .map(|e| {
            let used = fs::metadata(marker(&e.path(), "last-used")).or_else(|_| e.metadata()).and_then(|m| m.modified()).ok();
            let age = used.and_then(|t| now.duration_since(t).ok()).unwrap_or(Duration::ZERO);
            (e.file_name().to_string_lossy().to_string(), age)
        })
        .collect()
}

/// Which bases to remove: past the `keep` most recently used (never
/// `current`), those unused for longer than `stale`; and temporaries a
/// killed run left (a day old).
pub(crate) fn stale(entries: &[(String, Duration)], current: &str, keep: usize, stale: Duration) -> Vec<String> {
    let mut sorted: Vec<&(String, Duration)> = entries.iter().filter(|(n, _)| !n.contains(".tmp")).collect();
    sorted.sort_by_key(|(_, age)| *age);
    let mut out: Vec<String> = sorted.iter().skip(keep).filter(|(n, age)| n != current && *age > stale).map(|(n, _)| n.clone()).collect();
    out.extend(entries.iter().filter(|(n, age)| n.contains(".tmp") && *age > Duration::from_secs(24 * 3600)).map(|(n, _)| n.clone()));
    out
}

/// Removes stale bases (see [`stale`]); what it removed.
pub(crate) fn prune(root: &Path, current: &str) -> Vec<String> {
    let gone = stale(&bases(root), current, KEEP, STALE);
    gone.into_iter().filter(|n| remove(&root.join(n)).is_ok()).collect()
}

/// `--clean`: removes every cached base; what it removed (and failed to).
pub(crate) fn clean(root: &Path) -> (Vec<String>, Vec<String>) {
    let (mut gone, mut failed) = (Vec::new(), Vec::new());
    for (name, _) in bases(root) {
        match remove(&root.join(&name)) {
            Ok(()) => gone.push(name),
            Err(e) => failed.push(e),
        }
    }
    (gone, failed)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scratch(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("apex-ab-test-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&d);
        fs::create_dir_all(d.join(".ab")).unwrap();
        d
    }

    #[test]
    fn a_built_marker_is_reused_while_its_binaries_exist() {
        let dir = scratch("marker");
        let exe = dir.join("drive.exe");
        fs::write(&exe, "").unwrap();
        let bins: [Bin; 1] = [("apex-drive", "drive")];
        assert!(cached(&dir, "release", &bins).is_none());
        record(&dir, "release", &BTreeMap::from([("drive".to_string(), exe.clone())]));
        assert_eq!(cached(&dir, "release", &bins).unwrap()["drive"], exe);
        // Another profile, or a binary not built yet: build.
        assert!(cached(&dir, "fast-release", &bins).is_none());
        assert!(cached(&dir, "release", &[("apex-drive", "drive"), ("apex-tire-rig", "tire-rig")]).is_none());
        // The binary deleted: build again.
        fs::remove_file(&exe).unwrap();
        assert!(cached(&dir, "release", &bins).is_none());
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn the_least_recently_used_stale_bases_go() {
        let h = |n: u64| Duration::from_secs(n * 3600);
        let entries: Vec<(String, Duration)> = [("a", 1), ("b", 100), ("c", 2), ("d", 200), ("e", 3), ("f", 60), ("g.tmp9", 30)].iter().map(|(n, a)| (n.to_string(), h(*a))).collect();
        // Keep 4 (a, c, e, f); of b and d, only those unused 2 days.
        let mut gone = stale(&entries, "zzz", 4, h(48));
        gone.sort();
        assert_eq!(gone, ["b", "d", "g.tmp9"]);
        // Never the one in use.
        assert_eq!(stale(&entries, "d", 4, h(48)), ["b", "g.tmp9"]);
        assert_eq!(stale(&entries, "zzz", 4, h(500)), ["g.tmp9"]);
    }

    #[test]
    fn names_and_refs() {
        assert_eq!(dir_name("bb44857d0123456789abcdef"), "bb44857d01");
        assert!(resolve("--all").is_err());
        assert!(resolve("no-such-ref-for-apex-ab-tests").is_err());
        assert!(same_path(Path::new(r"\\?\C:\a\data\raw\"), Path::new("c:/a/data/raw")));
    }

    #[test]
    fn packages_are_found_in_a_tree() {
        let dir = scratch("pkgs");
        fs::create_dir_all(dir.join("tools/rig")).unwrap();
        fs::write(dir.join("tools/rig/Cargo.toml"), "[package]\nname = \"apex-tire-rig\"\n").unwrap();
        assert!(has_package(&dir, "apex-tire-rig"));
        assert!(!has_package(&dir, "apex-drive"));
        let _ = fs::remove_dir_all(&dir);
    }
}
