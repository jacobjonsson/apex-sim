# Photo-scanned textures are optional downloads, checked by hash, and the procedural ones stay without them

- Status: accepted
- Code: `tools/drive/src/textures.rs` (`Manifest`, `Set`, `fetch`, `verify`, `load`, `surface_textures`, `USER_AGENT`)
- Issues: APE-93, APE-136, APE-150

## Context

CC0 photo-scanned sets (asphalt, concrete, grass, soil, gravel) look better
than the procedural layers, but are ~26 MB of JPEGs and 16-bit PNG normal
maps (34 MB with the optional gravel set): too much for git.

## Decision

- `data/textures/manifest.toml` lists each set: the layer it replaces,
  source, page, author, licence, the ground it covers, and its files with
  name, URL, size, the MD5 the source publishes and the SHA-256 once
  fetched. Maps may share one packed file (Poly Haven's `arm`: AO in red,
  roughness in green, metalness in blue), downloaded once. A set marked
  `optional` (gravel) is left out of a default fetch (APE-136).
- The files live in `data/raw/textures/<set>/<name>` (git-ignored),
  fetched on demand by `drive textures fetch`, which lists every file with
  its URL and size and asks first. Each download is checked (size, MD5 and
  SHA-256 where known) before it replaces anything.
- The download's User-Agent is deliberately generic: it says what kind of
  client this is, nothing more.
- Loading decodes every set whose files are all there, a thread per set
  (0.24 s for the four instead of 0.77 s one after another, APE-150). A
  set that is missing or does not decode is left out, its layer
  procedural, and said so. With no files at all the renderer keeps the
  procedural textures exactly: a fresh checkout looks as before.

## Consequences

Stand-ins made from the procedural layers (`drive textures standin`) let
the whole path be tried without downloads.
