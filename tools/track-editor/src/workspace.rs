use apex_track_import::grid::Grid;
use apex_track_import::recipe::{Recipe, load_recipe};
use std::path::{Path, PathBuf};

#[derive(Debug, Clone)]
pub struct Workspace {
    pub data: PathBuf,
    pub out: PathBuf,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Build {
    Current,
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

#[derive(Debug, Clone, serde::Serialize)]
pub struct TrackInfo {
    pub id: String,
    pub name: String,
    pub file: String,
    pub recipe: Option<String>,
    pub raw: Option<String>,
    pub has_raw: bool,
    pub built: bool,
    pub previewed: bool,
    pub epsg: Option<u32>,
    pub country: Option<String>,
    pub layout: Option<String>,
    pub frozen: bool,
}

pub fn frozen_in(references: &[String], file: &str) -> bool {
    let key = format!("\"data/{file}\"");
    references.iter().any(|t| t.contains(&key))
}

impl Workspace {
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

    pub fn at(root: &Path) -> Self {
        Self { data: root.join("data"), out: root.join("out") }
    }

    pub fn rel(&self, p: &Path) -> String {
        apex_track_import::slashed(p.strip_prefix(self.root()).unwrap_or(p))
    }

    pub fn root(&self) -> PathBuf {
        self.data.parent().unwrap_or(Path::new(".")).to_path_buf()
    }

    pub fn raw_dir(&self, t: &TrackInfo) -> Option<PathBuf> {
        t.raw.as_ref().map(|r| self.root().join(r))
    }

    pub fn editor_dir(&self, id: &str) -> PathBuf {
        self.out.join("track-editor").join(id)
    }

    pub fn diagnostics_dir(&self, t: &TrackInfo, build: Build) -> PathBuf {
        match build {
            Build::Current => {
                let stem = Path::new(&t.file).file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
                self.out.join("track-import").join(stem)
            }
            Build::Preview => self.preview_dir(&t.id).join("diagnostics"),
        }
    }

    pub fn recipes(&self) -> Vec<PathBuf> {
        let mut v: Vec<PathBuf> = std::fs::read_dir(self.data.join("tracks").join("import"))
            .map(|d| d.filter_map(|e| e.ok().map(|e| e.path())).filter(|p| p.extension().is_some_and(|e| e == "toml")).collect())
            .unwrap_or_default();
        v.sort();
        v
    }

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
            let previewed = Path::new(&file).file_name().is_some_and(|f| self.preview_dir(&id).join(f).is_file());
            TrackInfo {
                id,
                name,
                built: self.data.join(&file).exists(),
                previewed,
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

    pub fn recipe(&self, t: &TrackInfo) -> Result<(PathBuf, Recipe), String> {
        let rel = t.recipe.as_ref().ok_or_else(|| format!("{} has no import recipe", t.id))?;
        let path = self.data.parent().unwrap_or(Path::new(".")).join(rel);
        let r = load_recipe(&path.to_string_lossy()).map_err(|e| e.to_string())?;
        Ok((path, r))
    }

    pub fn preview_dir(&self, id: &str) -> PathBuf {
        self.editor_dir(id).join("preview")
    }

    pub fn build_files(&self, t: &TrackInfo, build: Build) -> (PathBuf, String) {
        match build {
            Build::Current => (self.data.clone(), t.file.clone()),
            Build::Preview => {
                let name = Path::new(&t.file).file_name().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
                (self.preview_dir(&t.id), name)
            }
        }
    }

    pub fn edits_path(&self, t: &TrackInfo) -> Option<PathBuf> {
        let rel = t.recipe.as_ref()?;
        Some(apex_track_import::edits::path_for(&self.data.parent().unwrap_or(Path::new(".")).join(rel)))
    }

    pub fn notes_path(&self, t: &TrackInfo) -> Option<PathBuf> {
        let edits = self.edits_path(t)?;
        let name = edits.file_name()?.to_string_lossy().replace(".edits.toml", ".notes.toml");
        Some(edits.with_file_name(name))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize)]
pub struct Frame {
    pub origin: [f64; 3],
    pub epsg: u32,
}

impl Frame {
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

fn scenery_frame(text: &str) -> Option<[f64; 3]> {
    let far = text.split("\n[far]").nth(1)?;
    let line = far.lines().find(|l| l.trim_start().starts_with("frame"))?;
    let inner = line.split_once('[')?.1.split_once(']')?.0;
    let v: Vec<f64> = inner.split(',').filter_map(|s| s.trim().parse().ok()).collect();
    (v.len() == 3).then(|| [v[0], v[1], v[2]])
}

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

    #[test]
    fn zandvoort_is_a_track_with_a_recipe() {
        let ws = Workspace { data: PathBuf::from("../../data"), out: PathBuf::from("../../out") };
        let t = ws.tracks().into_iter().find(|t| t.id == "zandvoort").unwrap();
        assert_eq!(t.recipe.as_deref(), Some("data/tracks/import/zandvoort.toml"));
        assert_eq!(t.epsg, Some(28992));
        let f = Frame::of_build(&ws.data, &t.file, Grid::Rd).unwrap();
        assert!((f.origin[0] - 97408.7).abs() < 0.1 && (f.origin[1] - 489403.3).abs() < 0.1, "{f:?}");
        assert!(ws.edits_path(&t).unwrap().ends_with("tracks/edits/zandvoort.edits.toml"));
        assert!(ws.notes_path(&t).unwrap().ends_with("tracks/edits/zandvoort.notes.toml"));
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
