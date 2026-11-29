use crate::{far, fetch, lap, library, pit, stands, terrain};
use serde::Deserialize;

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Recipe {
    pub name: String,
    pub output: String,
    pub bbox: [f64; 4],
    #[serde(default)]
    pub terrain: terrain::Source,
    pub raw: String,
    #[serde(default = "default_dtm")]
    pub dtm: String,
    #[serde(default = "default_outline")]
    pub outline: String,
    #[serde(default = "default_edges")]
    pub edges: String,
    #[serde(default = "default_dsm")]
    pub dsm: String,
    #[serde(default = "default_features")]
    pub features: String,
    pub dtm_margin: Option<f64>,
    pub start_node: Option<u64>,
    #[serde(default)]
    pub layout: lap::Hint,
    pub ways: Option<Vec<u64>>,
    pub start: Option<[f64; 2]>,
    #[serde(default)]
    pub pit_lane: pit::Hint,
    #[serde(default)]
    pub intensity: bool,
    #[serde(default)]
    pub photo: bool,
    pub width: Option<f64>,
    #[serde(default)]
    pub despike: bool,
    #[serde(default)]
    pub bridges: bool,
    #[serde(default)]
    pub ponds: bool,
    #[serde(default)]
    pub kerbs: KerbSource,
    #[serde(default)]
    pub barriers: BarrierSource,
    #[serde(default)]
    pub barrier_closeups: Vec<(String, f64, f64, f64)>,
    pub kerb_width: f64,
    pub verge_width: f64,
    pub grid_offset: f64,
    #[serde(default)]
    pub runoff: Vec<apex_track::RunoffDefinition>,
    #[serde(default)]
    pub runoff_zones: RunoffSource,
    pub margin: f64,
    pub cell: f64,
    pub notes: Vec<String>,
    pub library: Option<library::Info>,
    #[serde(default)]
    pub stand: Vec<stands::Def>,
    pub far: Option<far::Recipe>,
    pub region: Option<apex_track::GroundRegion>,
}

impl Recipe {
    pub fn ground_region(&self) -> apex_track::GroundRegion {
        let [south, west, north, east] = self.bbox;
        self.region.unwrap_or_else(|| apex_track::GroundRegion::guess(0.5 * (south + north), 0.5 * (west + east), self.terrain == terrain::Source::Ahn4))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum KerbSource {
    #[default]
    Curvature,
    Photo,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BarrierSource {
    #[default]
    Mapped,
    Measured,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RunoffSource {
    #[default]
    Recipe,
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
    recipe.terrain = recipe.terrain.located(recipe.bbox);
    fetch::check_bbox(recipe.terrain, recipe.bbox).map_err(|e| format!("{path}: {e}"))?;
    if !recipe.terrain.has_intensity() && recipe.intensity {
        return Err(format!("{path}: the terrain source {:?} has no LiDAR intensity tiles yet; drop `intensity`", recipe.terrain).into());
    }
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
