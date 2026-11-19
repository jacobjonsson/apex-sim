//! `track-editor build` and `track-editor fetch`: the importer's pipeline
//! (`apex_track_import::pipeline`) from the command line, and as the
//! editor's jobs run it (a child process of this executable). The one way
//! to build or fetch a track (APE-435).
//!
//! TRACK is a track's id (`zandvoort`, or a recipe's stem not yet in the
//! library) or a recipe's path. Both run in the repository's root, with the
//! recipe named relative to it (`data/tracks/import/<id>.toml`), as the
//! generated files' headers say where they come from.

use crate::cli::Args;
use crate::workspace::Workspace;
use apex_track_import::{fetch, pipeline};
use std::path::{Path, PathBuf};

/// A path given on the command line, relative to the repository's root
/// (forward slashes) when it is inside it, else absolute.
fn root_relative(root: &Path, p: &str) -> Result<String, String> {
    let abs = std::path::absolute(p).map_err(|e| format!("{p}: {e}"))?;
    Ok(match abs.strip_prefix(root) {
        Ok(rel) => rel.to_string_lossy().replace('\\', "/"),
        Err(_) => abs.to_string_lossy().into_owned(),
    })
}

/// The recipe TRACK names, relative to the root, and the track's id (the
/// library's, else the recipe's stem).
pub fn resolve(ws: &Workspace, track: &str) -> Result<(String, String), String> {
    let root = ws.root();
    let is_path = track.ends_with(".toml") || track.contains(['/', '\\']);
    let tracks = ws.tracks();
    if is_path {
        let rel = root_relative(&root, track)?;
        if !root.join(&rel).is_file() {
            return Err(format!("{track}: no such recipe"));
        }
        let id = tracks
            .iter()
            .find(|t| t.recipe.as_deref() == Some(rel.as_str()))
            .map(|t| t.id.clone())
            .unwrap_or_else(|| Path::new(&rel).file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default());
        return Ok((rel, id));
    }
    if let Some(t) = tracks.iter().find(|t| t.id == track) {
        let recipe = t.recipe.clone().ok_or_else(|| format!("{track} has no import recipe (data/tracks/import/)"))?;
        return Ok((recipe, t.id.clone()));
    }
    let rel = format!("data/tracks/import/{track}.toml");
    if root.join(&rel).is_file() {
        return Ok((rel, track.to_string()));
    }
    let ids: Vec<String> = tracks.iter().filter(|t| t.recipe.is_some()).map(|t| t.id.clone()).collect();
    Err(format!("no track or recipe {track:?} (tracks with a recipe: {}; or give a recipe's path)", ids.join(", ")))
}

/// Moves into the repository's root, where the pipeline's relative paths
/// (`data/`, `out/track-import/`) are.
fn enter_root(ws: &Workspace) -> Result<(), String> {
    std::env::set_current_dir(ws.root()).map_err(|e| format!("{}: {e}", ws.root().display()))
}

pub const BUILD_USAGE: &str = "usage: track-editor build TRACK [--apply] [--out DIR] [--no-edits | --edits FILE] [--summary FILE]
  a preview build into out/track-editor/<id>/preview/ (or --out DIR): data/ and the library are left alone,
  the far land is copied from data/. --apply builds into data/ as the sim loads it (the far land too) and
  writes the library entry: only with Jacob's OK (Zandvoort's files are the FF1600 envelope's frozen inputs).
  TRACK: a track's id or a recipe's path.";

/// `track-editor build TRACK ...`.
pub fn build(ws: &Workspace, args: &[String]) -> Result<(), String> {
    let a = Args::parse(args)?;
    if a.has("--help") {
        outln!("{BUILD_USAGE}");
        return Ok(());
    }
    a.only(&["--apply", "--out", "--no-edits", "--edits", "--summary"]).map_err(|e| format!("{}\n{BUILD_USAGE}", e.lines().next().unwrap_or("")))?;
    let [track] = a.positional.as_slice() else { return Err(format!("build needs one TRACK\n{BUILD_USAGE}")) };
    if a.has("--apply") && a.get("--out").is_some() {
        return Err(format!("--apply builds into data/, --out into DIR: one or the other\n{BUILD_USAGE}"));
    }
    if a.has("--no-edits") && a.get("--edits").is_some() {
        return Err(format!("--edits and --no-edits: one or the other\n{BUILD_USAGE}"));
    }
    let (recipe, id) = resolve(ws, track)?;
    let root = ws.root();
    let path = |k: &str| a.get(k).map(|p| root_relative(&root, p).map(PathBuf::from)).transpose();
    let out = if a.has("--apply") { None } else { Some(path("--out")?.unwrap_or_else(|| ws.preview_dir(&id))) };
    let (edits, summary_path) = (path("--edits")?, path("--summary")?);
    enter_root(ws)?;
    let opts = pipeline::BuildOptions { out, edits, no_edits: a.has("--no-edits"), ..pipeline::BuildOptions::new("data", recipe) };
    let summary = pipeline::build(&opts);
    if let Some(p) = &summary_path {
        summary.write(p)?;
    }
    match summary.error {
        Some(e) => Err(e),
        None => Ok(()),
    }
}

pub const FETCH_USAGE: &str = "usage: track-editor fetch TRACK [--dry-run] [--force] [--far] [--yes]
  downloads the recipe's inputs into its data/raw/ folder: lists each file, URL and size, then asks
  (--dry-run: only lists; --yes: does not ask, for downloads already OKed in chat; --far: only the far land's;
  --force: again, though on disk). Downloads need Jacob's OK. TRACK: a track's id or a recipe's path.";

/// `track-editor fetch TRACK ...`.
pub fn fetch(ws: &Workspace, args: &[String]) -> Result<(), String> {
    let a = Args::parse(args)?;
    if a.has("--help") {
        outln!("{FETCH_USAGE}");
        return Ok(());
    }
    a.only(&["--dry-run", "--force", "--far", "--yes"]).map_err(|e| format!("{}\n{FETCH_USAGE}", e.lines().next().unwrap_or("")))?;
    let [track] = a.positional.as_slice() else { return Err(format!("fetch needs one TRACK\n{FETCH_USAGE}")) };
    let (recipe, _) = resolve(ws, track)?;
    enter_root(ws)?;
    let opts = fetch::Options { dry_run: a.has("--dry-run"), force: a.has("--force"), far_only: a.has("--far"), yes: a.has("--yes") };
    pipeline::fetch(&recipe, Path::new("data"), opts).map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A track by its id, its recipe's path (relative, absolute, with
    /// backslashes) or a recipe's stem; the recipe always relative to the
    /// root, as the generated files' headers name it.
    #[test]
    fn tracks_resolve_by_id_or_recipe() {
        let ws = Workspace::at(&std::path::absolute("../..").unwrap());
        let want = ("data/tracks/import/zandvoort.toml".to_string(), "zandvoort".to_string());
        assert_eq!(resolve(&ws, "zandvoort").unwrap(), want);
        let abs = ws.root().join("data/tracks/import/zandvoort.toml");
        assert_eq!(resolve(&ws, &abs.to_string_lossy()).unwrap(), want);
        assert_eq!(resolve(&ws, &abs.to_string_lossy().replace('/', "\\")).unwrap(), want);
        // (The tests run in the crate's folder.)
        assert_eq!(resolve(&ws, "../../data/tracks/import/zandvoort.toml").unwrap(), want);
        assert_eq!(resolve(&ws, "paul_ricard").unwrap().0, "data/tracks/import/paul_ricard.toml");
        let e = resolve(&ws, "spa").unwrap_err();
        assert!(e.contains("zandvoort") && e.contains("spa"), "{e}");
        assert!(resolve(&ws, "data/tracks/import/spa.toml").unwrap_err().contains("no such recipe"));
    }
}
