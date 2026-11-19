//! What the editor works on: the tracks in the library and the recipes in
//! `data/tracks/import/`, each with its built files (in `data/`, or a
//! preview build in `out/track-editor/<id>/preview/`), its raw inputs
//! (`data/<recipe raw>`), its edits and notes files (`data/tracks/edits/`).
//!
//! The track frame is the source grid shifted so the start line is at the
//! origin (x east, y north, no rotation): [`Frame`] converts between them.

use apex_track_import::grid::Grid;
use apex_track_import::recipe::{Recipe, load_recipe};
use std::path::{Path, PathBuf};

/// Where the repository's data and output folders are.
#[derive(Debug, Clone)]
pub struct Workspace {
    /// `data/`.
    pub data: PathBuf,
    /// `out/`.
    pub out: PathBuf,
}

/// Which build of a track to read.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Build {
    /// The track files in `data/`, as the sim loads them.
    Current,
    /// The last preview build (`out/track-editor/<id>/preview/`).
    Preview,
}

impl Build {
    pub fn parse(s: Option<&str>) -> Result<Self, String> {
        match s {
            None | Some("current") => Ok(Self::Current),
            Some("preview") => Ok(Self::Preview),
            Some(other) => Err(format!("build {other:?} is current or preview")),
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Current => "current",
            Self::Preview => "preview",
        }
    }
}

/// One track the editor can open.
#[derive(Debug, Clone, serde::Serialize)]
pub struct TrackInfo {
    /// The library id, or the recipe's stem for a recipe not in the library.
    pub id: String,
    pub name: String,
    /// Track file relative to `data/` (`tracks/zandvoort.toml`).
    pub file: String,
    /// The recipe (`data/tracks/import/zandvoort.toml`), if it was imported.
    pub recipe: Option<String>,
    /// The raw inputs' folder (`data/raw/zandvoort`), if there is a recipe.
    pub raw: Option<String>,
    /// Whether the raw folder is there (a fresh worktree has none).
    pub has_raw: bool,
    /// Whether the track file has been built.
    pub built: bool,
    /// The source grid's EPSG code (28992 RD New, 27700 National Grid, 326xx UTM).
    pub epsg: Option<u32>,
    pub country: Option<String>,
    pub layout: Option<String>,
    /// Whether a governed reference (`data/reference/*.toml`, the FF1600
    /// envelope) pins the track file by its hash: applying a build then
    /// needs review. Zandvoort's is; a new track's is not.
    pub frozen: bool,
}

/// Whether any reference in `data/reference/` names `data/<file>` as a
/// frozen input (`"data/tracks/zandvoort.toml" = "<sha256>"`).
pub fn frozen_in(references: &[String], file: &str) -> bool {
    let key = format!("\"data/{file}\"");
    references.iter().any(|t| t.contains(&key))
}

impl Workspace {
    /// The repository's folders, found from the current directory upwards
    /// (the folder holding `data/tracks/library.toml`).
    pub fn find() -> Result<Self, String> {
        let mut dir = std::env::current_dir().map_err(|e| e.to_string())?;
        loop {
            if dir.join("data").join("tracks").join("library.toml").exists() {
                return Ok(Self::at(&dir));
            }
            if !dir.pop() {
                return Err("no data/tracks/library.toml here or above: run from the repository".into());
            }
        }
    }

    /// The folders of a repository (or a test's copy) at `root`.
    pub fn at(root: &Path) -> Self {
        Self { data: root.join("data"), out: root.join("out") }
    }

    /// The repository's root (the folder holding `data/`).
    pub fn root(&self) -> PathBuf {
        self.data.parent().unwrap_or(Path::new(".")).to_path_buf()
    }

    /// The raw inputs' folder of a track, if it has a recipe.
    pub fn raw_dir(&self, t: &TrackInfo) -> Option<PathBuf> {
        t.raw.as_ref().map(|r| self.root().join(r))
    }

    /// Where the editor keeps a track's preview build, job summaries and
    /// the command line's renders (`out/track-editor/<id>/`).
    pub fn editor_dir(&self, id: &str) -> PathBuf {
        self.out.join("track-editor").join(id)
    }

    /// The diagnostics folder of a build: `out/track-import/<stem>/` for
    /// the current one, `diagnostics/` in the preview folder.
    pub fn diagnostics_dir(&self, t: &TrackInfo, build: Build) -> PathBuf {
        match build {
            Build::Current => {
                let stem = Path::new(&t.file).file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
                self.out.join("track-import").join(stem)
            }
            Build::Preview => self.preview_dir(&t.id).join("diagnostics"),
        }
    }

    /// The recipes in `data/tracks/import/`, by path.
    pub fn recipes(&self) -> Vec<PathBuf> {
        let mut v: Vec<PathBuf> = std::fs::read_dir(self.data.join("tracks").join("import"))
            .map(|d| d.filter_map(|e| e.ok().map(|e| e.path())).filter(|p| p.extension().is_some_and(|e| e == "toml")).collect())
            .unwrap_or_default();
        v.sort();
        v
    }

    /// Every track: the library's, then recipes not (yet) in it.
    pub fn tracks(&self) -> Vec<TrackInfo> {
        let library = apex_track::TrackLibrary::load(&self.data).map(|l| l.tracks).unwrap_or_default();
        let recipes: Vec<(PathBuf, Recipe)> = self.recipes().into_iter().filter_map(|p| load_recipe(&p.to_string_lossy()).ok().map(|r| (p, r))).collect();
        let mut out = Vec::new();
        let references: Vec<String> = std::fs::read_dir(self.data.join("reference"))
            .map(|d| d.filter_map(|e| e.ok().map(|e| e.path())).filter(|p| p.extension().is_some_and(|e| e == "toml")).filter_map(|p| std::fs::read_to_string(p).ok()).collect())
            .unwrap_or_default();
        let rel = |p: &Path| p.strip_prefix(self.data.parent().unwrap_or(Path::new("."))).unwrap_or(p).to_string_lossy().replace('\\', "/");
        let info = |id: String, name: String, file: String, recipe: Option<&(PathBuf, Recipe)>, country: Option<String>, layout: Option<String>| {
            let raw = recipe.map(|(_, r)| self.data.join(&r.raw));
            TrackInfo {
                id,
                name,
                built: self.data.join(&file).exists(),
                frozen: frozen_in(&references, &file),
                file,
                recipe: recipe.map(|(p, _)| rel(p)),
                has_raw: raw.as_ref().is_some_and(|r| r.is_dir()),
                raw: raw.as_deref().map(rel),
                epsg: recipe.map(|(_, r)| r.terrain.grid().epsg()),
                country,
                layout,
            }
        };
        for e in &library {
            let recipe = recipes.iter().find(|(_, r)| format!("{}.toml", r.output) == e.file);
            out.push(info(e.id.clone(), e.name.clone(), e.file.clone(), recipe, Some(e.country.clone()), Some(e.layout.clone())));
        }
        for r in &recipes {
            let file = format!("{}.toml", r.1.output);
            if library.iter().any(|e| e.file == file) {
                continue;
            }
            let id = r.0.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
            out.push(info(id, r.1.name.clone(), file, Some(r), None, None));
        }
        out
    }

    /// The recipe of a track, parsed, and its path.
    pub fn recipe(&self, t: &TrackInfo) -> Result<(PathBuf, Recipe), String> {
        let rel = t.recipe.as_ref().ok_or_else(|| format!("{} has no import recipe", t.id))?;
        let path = self.data.parent().unwrap_or(Path::new(".")).join(rel);
        let r = load_recipe(&path.to_string_lossy()).map_err(|e| e.to_string())?;
        Ok((path, r))
    }

    /// The folder a preview build of a track goes to.
    pub fn preview_dir(&self, id: &str) -> PathBuf {
        self.editor_dir(id).join("preview")
    }

    /// The data folder and track file (relative to it) of a build, as
    /// `Track::load` takes them.
    pub fn build_files(&self, t: &TrackInfo, build: Build) -> (PathBuf, String) {
        match build {
            Build::Current => (self.data.clone(), t.file.clone()),
            Build::Preview => {
                let name = Path::new(&t.file).file_name().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
                (self.preview_dir(&t.id), name)
            }
        }
    }

    /// The edits file of a track (`data/tracks/edits/<stem>.edits.toml`).
    pub fn edits_path(&self, t: &TrackInfo) -> Option<PathBuf> {
        let rel = t.recipe.as_ref()?;
        Some(apex_track_import::edits::path_for(&self.data.parent().unwrap_or(Path::new(".")).join(rel)))
    }

    /// The notes file of a track (`data/tracks/edits/<stem>.notes.toml`).
    pub fn notes_path(&self, t: &TrackInfo) -> Option<PathBuf> {
        let edits = self.edits_path(t)?;
        let name = edits.file_name()?.to_string_lossy().replace(".edits.toml", ".notes.toml");
        Some(edits.with_file_name(name))
    }
}

/// Where a track frame sits on its source grid.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize)]
pub struct Frame {
    /// The grid point at the track frame's origin: easting, northing [m],
    /// and the height of z = 0 above the grid's datum [m].
    pub origin: [f64; 3],
    pub epsg: u32,
}

impl Frame {
    /// Read from a built track: the scenery file's `[far] frame` (exact),
    /// else the track file's header comment (`... at RD New E 97408.9, N
    /// 489403.0; z up ... -0.82 m above NAP`).
    pub fn of_build(data_dir: &Path, track_file: &str, grid: Grid) -> Result<Self, String> {
        let track_path = data_dir.join(track_file);
        let scenery = track_path.with_file_name(format!("{}.scenery.toml", track_path.file_stem().map(|s| s.to_string_lossy()).unwrap_or_default()));
        if let Ok(text) = std::fs::read_to_string(&scenery)
            && let Some(origin) = scenery_frame(&text)
        {
            return Ok(Self { origin, epsg: grid.epsg() });
        }
        let text = std::fs::read_to_string(&track_path).map_err(|e| format!("{}: {e}", track_path.display()))?;
        header_frame(&text).map(|origin| Self { origin, epsg: grid.epsg() }).ok_or_else(|| format!("{}: no frame line in its header", track_path.display()))
    }

    pub fn grid_point(self, x: f64, y: f64) -> [f64; 2] {
        [self.origin[0] + x, self.origin[1] + y]
    }

    pub fn frame_point(self, e: f64, n: f64) -> [f64; 2] {
        [e - self.origin[0], n - self.origin[1]]
    }
}

/// `frame = [e, n, z]` in a scenery file's `[far]` table.
fn scenery_frame(text: &str) -> Option<[f64; 3]> {
    let far = text.split("\n[far]").nth(1)?;
    let line = far.lines().find(|l| l.trim_start().starts_with("frame"))?;
    let inner = line.split_once('[')?.1.split_once(']')?.0;
    let v: Vec<f64> = inner.split(',').filter_map(|s| s.trim().parse().ok()).collect();
    (v.len() == 3).then(|| [v[0], v[1], v[2]])
}

/// The track file header's frame line: `E <e>, N <n>; ... , <z> m above`.
fn header_frame(text: &str) -> Option<[f64; 3]> {
    let line = text.lines().take(60).find(|l| l.starts_with("# Frame:") && l.contains(" E "))?;
    let after_e = line.split(" E ").nth(1)?;
    let (e, rest) = after_e.split_once(", N ")?;
    let (n, rest) = rest.split_once(';')?;
    let z = rest.rsplit_once(" m above")?.0.rsplit(' ').next()?;
    Some([e.trim().parse().ok()?, n.trim().parse().ok()?, z.trim().parse().ok()?])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frames_read_from_files() {
        let sc = "[ground]\nfile = \"a\"\n\n[far]\nfile = \"zandvoort.far.toml\"\nframe = [97408.947, 489403.048, -0.824]\n";
        assert_eq!(scenery_frame(sc), Some([97408.947, 489403.048, -0.824]));
        let head = "# Frame: x east, y north from the start/finish line at RD New E 97408.9, N 489403.0; z up from the lowest ground around, -0.82 m above NAP.\n";
        assert_eq!(header_frame(head), Some([97408.9, 489403.0, -0.82]));
    }

    /// Zandvoort is in the library with its recipe, and its frame is on RD New.
    #[test]
    fn zandvoort_is_a_track_with_a_recipe() {
        let ws = Workspace { data: PathBuf::from("../../data"), out: PathBuf::from("../../out") };
        let t = ws.tracks().into_iter().find(|t| t.id == "zandvoort").unwrap();
        assert_eq!(t.recipe.as_deref(), Some("data/tracks/import/zandvoort.toml"));
        assert_eq!(t.epsg, Some(28992));
        let f = Frame::of_build(&ws.data, &t.file, Grid::Rd).unwrap();
        assert!((f.origin[0] - 97408.9).abs() < 0.1 && (f.origin[1] - 489403.0).abs() < 0.1, "{f:?}");
        assert!(ws.edits_path(&t).unwrap().ends_with("tracks/edits/zandvoort.edits.toml"));
        assert!(ws.notes_path(&t).unwrap().ends_with("tracks/edits/zandvoort.notes.toml"));
        // The FF1600 envelope pins Zandvoort's files; Magny-Cours' are its own (APE-427).
        assert!(t.frozen);
        assert!(!ws.tracks().into_iter().find(|t| t.id == "magny_cours").unwrap().frozen);
    }

    #[test]
    fn frozen_means_named_by_a_reference() {
        let refs = vec!["[inputs]\n\"data/tracks/zandvoort.toml\" = \"ff62\"\n".to_string()];
        assert!(frozen_in(&refs, "tracks/zandvoort.toml"));
        assert!(!frozen_in(&refs, "tracks/zandvoort.height.toml"));
        assert!(!frozen_in(&refs, "tracks/paul_ricard.toml"));
        assert!(!frozen_in(&[], "tracks/zandvoort.toml"));
    }
}
