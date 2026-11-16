# Sources, licences and consent

`scripts/tgen/catalog.py` is the source catalogue: provider, dataset
type, coverage, resolution, CRS, date, licence, attribution, whether it
may be redistributed in a derived track, access and limits. Discovery
ranks the entries covering the circuit; `sources.json` in the discovery
directory is that list with download status and confidence.

Access levels:
- `track_import`: tools/track-import fetches and uses it (England: EA
  LiDAR 1 m with DSM and intensity; Wallonia: SPW MNT 1 m; Lombardy:
  DTM 5 m; OpenStreetMap everywhere).
- `tgen`: queried by this skill (Nominatim, Wikidata, Overpass summaries,
  Wikimedia Commons).
- `manual`: real and usable but needing a person or new code: USGS 3DEP,
  AHN (NL), IGN (FR), German states, CNIG (ES), swisstopo, Austria,
  Denmark, Finland, Norway, Japan GSI, Australia ELVIS, OpenTopography,
  Copernicus GLO-30, imagery (Sentinel-2, NAIP, PDOK, IGN), CC0 texture
  libraries, CC-licensed models.
- `reference`: listed so nobody uses them: Esri World Imagery (viewing
  only) and commercial simulators' scanned tracks (never).

## Rules

- Discovery makes lookups only (geocoder, Wikidata facts, Overpass tags
  and bounding boxes). Dataset downloads happen in `fetch` or
  `reconstruct --allow-download`, after the user agrees in chat to the
  listed files (CLAUDE.md).
- Network answers are cached by URL in `TRACK_GEN_CACHE` (default
  `out/track-gen/_cache`), for reproducible and offline (`--offline`)
  reruns.
- Requests carry a generic User-Agent and no personal data; Nominatim's
  one request per second is kept.
- A derived track inherits share-alike terms: anything built from
  OpenStreetMap is ODbL. Track files and library entries say so
  (track-import writes the notes).
- Unclear terms: record them as unknown, do not ship, ask.

## Adding a terrain source

Add it to track-import (`tools/track-import/src/terrain.rs`: grid,
download URL, datum, credits) and to the catalogue with `access:
"track_import"` and `track_import_terrain`. Discovery then writes draft
recipes for circuits it covers.
