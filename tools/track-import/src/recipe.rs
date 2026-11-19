//! The recipe a track is built from (`data/tracks/import/<track>.toml`):
//! the area, the raw inputs, the lap and the options (see `pipeline` for
//! how a build uses it).

use crate::{far, fetch, lap, library, pit, stands, terrain};
use serde::Deserialize;

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Recipe {
    pub name: String,
    /// Output path without extension, relative to `data/`.
    pub output: String,
    /// Area to fetch: [south, west, north, east], WGS84 degrees.
    pub bbox: [f64; 4],
    /// Who serves the terrain (default: the Environment Agency; see
    /// `terrain`).
    #[serde(default)]
    pub terrain: terrain::Source,
    /// Folder of the raw inputs, relative to `data/`.
    pub raw: String,
    /// Input file names inside `raw` (defaults: `dtm_1m.tif`,
    /// `osm_raceway.json`, `osm_grass.json`).
    #[serde(default = "default_dtm")]
    pub dtm: String,
    #[serde(default = "default_outline")]
    pub outline: String,
    #[serde(default = "default_edges")]
    pub edges: String,
    /// The surface model and the barrier/building ways for the scenery
    /// (defaults: `dsm_1m.tif`, `osm_features.json`).
    #[serde(default = "default_dsm")]
    pub dsm: String,
    #[serde(default = "default_features")]
    pub features: String,
    /// Terrain fetched beyond the bbox on each side [m]; default 2 x margin.
    pub dtm_margin: Option<f64>,
    /// The OpenStreetMap node of the start/finish line (tagged
    /// `raceway=start-finish`): the lap is found from it and `layout`.
    pub start_node: Option<u64>,
    /// Which loop from the start node is the lap.
    #[serde(default)]
    pub layout: lap::Hint,
    /// Instead: the lap's way ids in driving order.
    pub ways: Option<Vec<u64>>,
    /// Start/finish line: the centreline point nearest this [lat, lon]
    /// (default: the start node).
    pub start: Option<[f64; 2]>,
    /// The pit lane (APE-100): found in the outline's raceway ways unless
    /// this says otherwise (`none`, `ways`, `width`; see `pit`).
    #[serde(default)]
    pub pit_lane: pit::Hint,
    /// Measure the asphalt edges in the Environment Agency's National LIDAR
    /// Programme intensity tiles (`intensity_*.tif` in `raw`, from `fetch`).
    #[serde(default)]
    pub intensity: bool,
    /// Measure the asphalt edges in the aerial photo instead (APE-316; the
    /// Netherlands: PDOK's, `photo_<layer>.tif` in `raw`, from `fetch`).
    #[serde(default)]
    pub photo: bool,
    /// Typical asphalt width [m] where OpenStreetMap maps too few grass
    /// edges to measure it (approximate; set from published figures).
    pub width: Option<f64>,
    /// Bridge dips in the heights along the lap where the ground model has
    /// a filled gap under the track (a tunnel beneath it; see
    /// `build::Settings::despike`). Off by default.
    #[serde(default)]
    pub despike: bool,
    /// Fill the ground under the bridge decks the lap crosses, where the
    /// surface model shows a deck over a dip in the ground model (a road
    /// below; see `decks`). Needs the surface model. Off by default.
    #[serde(default)]
    pub bridges: bool,
    /// Where the kerbs come from (APE-354): `apex_track`'s rule by
    /// curvature (the default), or measured in the aerial photo
    /// (`"photo"`, needs `photo`; see `kerbs`).
    #[serde(default)]
    pub kerbs: KerbSource,
    /// Where the barriers come from (APE-357): OpenStreetMap's ways,
    /// checked against the surface model (the default), or `"measured"`:
    /// those and the ones the surface model shows that are not mapped,
    /// round the whole lap, so the sim places no rails of its own (see
    /// `barriers`).
    #[serde(default)]
    pub barriers: BarrierSource,
    /// Close-ups for `barriers.png`: [name, metres along the lap, metres
    /// to the left of the centreline, size in metres].
    #[serde(default)]
    pub barrier_closeups: Vec<(String, f64, f64, f64)>,
    /// Passed through to the track file.
    pub kerb_width: f64,
    pub verge_width: f64,
    pub grid_offset: f64,
    /// Run-off zones (`[[runoff]]`, APE-296), passed through to the track
    /// file: gravel traps and paved run-off placed by hand along the built
    /// lap (`from`, `to` in metres from its start/finish line).
    #[serde(default)]
    pub runoff: Vec<apex_track::RunoffDefinition>,
    /// Where the run-off zones come from (APE-356): the recipe's
    /// `[[runoff]]` (the default), or measured in the aerial photo
    /// (`"photo"`, needs `photo` and `kerbs = "photo"`; see `runoff`).
    #[serde(default)]
    pub runoff_zones: RunoffSource,
    /// Ground margin around the track [m] and its sample spacing [m].
    pub margin: f64,
    pub cell: f64,
    /// Comment lines for the top of the track file (sources, licences).
    pub notes: Vec<String>,
    /// The track's entry in the track library (`data/tracks/library.toml`),
    /// written by the build: venue name, layout, country, a credits note.
    pub library: Option<library::Info>,
    /// Grandstands and the paddock's big buildings traced on the aerial
    /// photo (`[[stand]]`, APE-359; see `stands`).
    #[serde(default)]
    pub stand: Vec<stands::Def>,
    /// The far land kilometres round the circuit (APE-130), from coarse
    /// LiDAR and OpenStreetMap land use; layouts of one venue share it.
    pub far: Option<far::Recipe>,
}

/// Where a recipe's kerbs come from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum KerbSource {
    /// None in the track file: `apex_track` puts them on the bends.
    #[default]
    Curvature,
    /// Measured in the aerial photo (`kerbs`), listed in the track file.
    Photo,
}

/// Where a recipe's barriers come from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BarrierSource {
    /// OpenStreetMap's barrier ways (checked against the surface model);
    /// the sim places guard rails where none is mapped.
    #[default]
    Mapped,
    /// Those and the barriers the surface model shows that are not
    /// mapped: all there is round the lap.
    Measured,
}

/// Where a recipe's run-off zones come from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RunoffSource {
    /// The recipe's `[[runoff]]` tables, placed by hand.
    #[default]
    Recipe,
    /// Measured in the aerial photo (`runoff`), listed in the track file.
    Photo,
}

fn default_dtm() -> String {
    "dtm_1m.tif".into()
}

fn default_outline() -> String {
    "osm_raceway.json".into()
}

fn default_edges() -> String {
    "osm_grass.json".into()
}

fn default_dsm() -> String {
    "dsm_1m.tif".into()
}

fn default_features() -> String {
    "osm_features.json".into()
}

pub fn load_recipe(path: &str) -> Result<Recipe, Box<dyn std::error::Error>> {
    let mut recipe: Recipe = toml::from_str(&std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?).map_err(|e| format!("{path}: {e}"))?;
    // A worldwide terrain source takes the UTM zone (and the photo) of the bbox.
    recipe.terrain = recipe.terrain.located(recipe.bbox);
    fetch::check_bbox(recipe.terrain, recipe.bbox).map_err(|e| format!("{path}: {e}"))?;
    if !recipe.terrain.has_intensity() && recipe.intensity {
        return Err(format!("{path}: the terrain source {:?} has no LiDAR intensity tiles yet; drop `intensity`", recipe.terrain).into());
    }
    // Copernicus GLO-30's far grids (APE-418) are resampled to its 10 m.
    if let Some(f) = recipe.far.as_ref().filter(|f| recipe.terrain.far_surface_only() && f.cell != crate::copernicus::CELL) {
        return Err(format!("{path}: [far] cell = {}: the far land from Copernicus GLO-30 is resampled to {} m", f.cell, crate::copernicus::CELL).into());
    }
    if recipe.photo && !recipe.terrain.has_photo() {
        return Err(format!("{path}: no aerial photo is served for the terrain source {:?}'s region; drop `photo`", recipe.terrain).into());
    }
    if recipe.kerbs == KerbSource::Photo && !recipe.photo {
        return Err(format!("{path}: kerbs = \"photo\" needs the aerial photo (`photo = true`)").into());
    }
    if recipe.runoff_zones == RunoffSource::Photo && !(recipe.photo && recipe.kerbs == KerbSource::Photo) {
        return Err(format!("{path}: runoff_zones = \"photo\" needs the aerial photo and its kerbs (`photo = true`, `kerbs = \"photo\"`)").into());
    }
    if recipe.runoff_zones == RunoffSource::Photo && !recipe.runoff.is_empty() {
        return Err(format!("{path}: runoff_zones = \"photo\" measures the run-off; drop the [[runoff]] tables").into());
    }
    if recipe.photo && recipe.intensity {
        return Err(format!("{path}: measure the edges in `intensity` or `photo`, not both").into());
    }
    Ok(recipe)
}
