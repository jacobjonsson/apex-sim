#![allow(missing_debug_implementations)]

pub mod apply;
pub mod barriers;
pub mod build;
pub mod copernicus;
pub mod decks;
pub mod cover;
pub mod diagnostics;
pub mod edits;
pub mod elevation;
pub mod far;
pub mod fetch;
pub mod geotiff;
pub mod grid;
pub mod inflate;
pub mod jpeg;
pub mod kerbs;
pub mod lap;
pub mod library;
pub mod osm;
pub mod photo;
pub mod photo_dates;
pub mod pipeline;
pub mod pit;
pub mod ponds;
pub mod profile;
pub mod provenance;
pub mod runoff;
pub mod scenery;
pub mod shadows;
pub mod stands;
pub mod terrain;
pub mod zones;
pub mod recipe;
pub mod rlp;

pub fn slashed(p: &std::path::Path) -> String {
    p.to_string_lossy().replace('\\', "/")
}
