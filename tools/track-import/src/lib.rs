//! The track importer: a track file and heightmap from public data. A
//! library only: the track editor is the one program that imports a track
//! (APE-435), and runs it:
//!   track-editor fetch TRACK [--dry-run] [--force] [--far]   download the inputs
//!     (--far: only the far land's)          (`pipeline::fetch`)
//!   track-editor build TRACK [--apply] [--out DIR] [--no-edits] [--edits FILE] [--summary FILE]
//!     a preview build into out/track-editor/<id>/preview/ (or DIR): the far
//!     land copied from data/, not rebuilt, diagnostics in DIR/diagnostics;
//!     data/ and the library are left alone. --apply builds into data/
//!     (the far land too) and writes the library entry.   (`pipeline::build`)
//!     --edits FILE    the hand edits from FILE, in place of the recipe's
//!                     data/tracks/edits/<stem>.edits.toml (none if missing)
//!     --no-edits      no hand edits
//!     --summary FILE  the build's summary as JSON (written on failure too)
//! TRACK is a track's id or its recipe's path; docs/TRACK_EDITOR.md.
//!
//! A build whose recipe has a `[library]` table also adds or refreshes the
//! track's entry in `data/tracks/library.toml` (see `library`). Hand edits
//! (`edits`: the track editor's, APE-413) are applied on every build, each
//! as close to the measurement it corrects as it goes (see `apply`); a build
//! without any is unchanged.
//!
//! The recipe gives the area (`bbox`, WGS84 south, west, north, east), the
//! folder for its raw inputs (`raw`, relative to `data/`, normally under
//! the git-ignored `data/raw/`), the lap, and options. The lap is found
//! from the OpenStreetMap start/finish node (`start_node`) and a `[layout]`
//! hint by walking the connected raceway ways (see `lap`); a recipe can
//! instead list the way ids in driving order (`ways`) and the start point
//! (`start`). `fetch` downloads the inputs into `raw` after asking (see
//! `fetch`). The build writes `data/<output>.toml` and
//! `data/<output>.height`, loads the result with `apex_track` to check it,
//! and writes diagnostics (overlay image, profile plots, checklist) to
//! `out/track-import/<output name>/` (see `diagnostics`); it fails if a
//! check fails. How each build step works: `build`.
//!
//! Inputs it understands:
//! - terrain: a GeoTIFF of one band of 32-bit floats on the recipe's
//!   terrain source's grid (`terrain`; the default is the Environment
//!   Agency's LIDAR Composite DTM from its WCS, on the British National
//!   Grid, EPSG:27700);
//! - outline and edges: Overpass API answers in JSON with `out geom;`.
//!   Edges are the `landuse=grass` ways (the asphalt's mapped border);
//! - the asphalt's edges measured in LiDAR intensity tiles (`intensity`)
//!   or in an aerial photo (`photo`, the Netherlands, France and
//!   Rhineland-Palatinate: an RGB GeoTIFF that `fetch` assembles from
//!   PDOK's, IGN's or the LVermGeo's JPEG tiles; see `photo`).
//!
//! The terrain sources by region, and how to add one:
//! docs/TRACK_SOURCES.md.

// The modules' input bundles hold borrowed rasters and tracks; printing
// them is no use.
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
pub mod json;
pub mod kerbs;
pub mod lap;
pub mod library;
pub mod osm;
pub mod photo;
pub mod pipeline;
pub mod pit;
pub mod profile;
pub mod provenance;
pub mod runoff;
pub mod scenery;
pub mod stands;
pub mod terrain;
pub mod zones;
pub mod recipe;
pub mod rlp;
