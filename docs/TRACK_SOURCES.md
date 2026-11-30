# Track sources

Open data the importer (`track-editor build`, the `apex-track-import`
library) can build a circuit from, by region: ground
(DTM) and surface (DSM) heights, and the aerial photo the asphalt edges,
kerbs and run-off are measured in. The lap, edges and scenery footprints
come from OpenStreetMap everywhere (Overpass API, ODbL 1.0). Checked by
real requests on 2026-11-18 (APE-416); "Supported" means a recipe can use
it today (`terrain = "..."`, `photo = true`).

All projected requests use the source's grid in metres (`grid.rs`: the
British National Grid, RD New, UTM on ETRS89/WGS84). Every download goes
through `track-editor fetch TRACK --dry-run` first (names, URLs, sizes);
fetch without `--dry-run` only after the user has OKed the downloads.

## Supported

| Region | Recipe | Data | Res. | Year | Grid | Endpoint | Limits | Licence, credit |
|---|---|---|---|---|---|---|---|---|
| England | `environment_agency` (default) | EA LIDAR Composite DTM and First Return DSM | 1 m | 2022 | British National Grid (27700) | WCS `environment.data.gov.uk/spatialdata/lidar-composite-*/wcs` | ~5 B/m^2 | OGL v3.0, "(c) Environment Agency" |
| England | `intensity = true` | National LIDAR Programme intensity tiles (asphalt edges) | 1 m | per survey | 27700 | survey catalogue search, 5 km zips | ~43 MB a tile | OGL v3.0 |
| Lombardy | `lombardia_dtm5` | Regione Lombardia DTM 5x5 (no DSM) | 5 m | 2015 | UTM 32N (32632) | ArcGIS ImageServer `exportImage` | LZW floats | CC BY 4.0 |
| Wallonia | `wallonia_mnt` | SPW Relief de la Wallonie MNT 2013-2014 (no DSM) | 1 m, sampled 2 m | 2013-14 | UTM 31N | GP service `GEOTRAITEMENT/Profil` (rows of heights as JSON) | ~100k samples a request | CC BY 4.0 |
| Netherlands | `ahn4` | AHN4 DTM and DSM | 0.5 m | 2020-22 | RD New (28992) | WCS `service.pdok.nl/rws/ahn/wcs/v1_0` | 4000 cells a side: 2 km tiles, assembled; deflate | CC0 1.0 |
| Netherlands | `photo = true` with `ahn4` | PDOK Luchtfoto 2024 Ortho HR | 8 cm (kept at 0.2 m) | 2024 | 28992 | WMS `service.pdok.nl/hwh/luchtfotorgb/wms/v1_0`, JPEG | 2500 px a side | CC BY 4.0, Beeldmateriaal Nederland |
| France (UTM 31: 0-6 E) | `ign_lidar_hd` | IGN LiDAR HD MNT and MNS | 0.5 m | 2021-25 | stored Lambert-93 (2154), asked for on UTM 31N (32631) | WMS-R `data.geopf.fr/wms-r` GetMap `FORMAT=image/geotiff`, layers `IGNF_LIDAR-HD_MN{T,S}_ELEVATION.ELEVATIONGRIDCOVERAGE.LAMB93` | 5010 px a side; uncompressed floats (16 MB/km^2): 1 km tiles, assembled; ~1 request/s | Licence Ouverte Etalab 2.0, "IGN, LiDAR HD" |
| France | `photo = true` with `ign_lidar_hd` | IGN BD ORTHO / ORTHO HR, latest mosaic (`ORTHOIMAGERY.ORTHOPHOTOS`) | 0.2 m | per departement (Nievre: September 2023) | 32631 | WMS-R `data.geopf.fr/wms-r`, JPEG | 5010 px (fetched at 2500) | Licence Ouverte Etalab 2.0, "IGN, BD ORTHO" |
| Germany, Rhineland-Palatinate | `rlp_dgm1` | LVermGeo RLP DGM1 and DOM1 (LiDAR) | 1 m | 2025 at the Nurburgring (per tile) | ETRS89 / UTM 32N (25832), DHHN2016 | `geobasis-rlp.de/data/dgm1/current/tif/dgm1_32_{E}_{N}_1_rp_{year}.tif` (and `dom1`): 1 km tiles by name, the year read from the folder's index filtered with `?P=dgm1_32_{E}_{N}_1_rp_*.tif` | LZW + horizontal predictor on floats; ~1.5 MB (ground), ~2 MB (surface) a tile | dl-de/by-2.0, "©GeoBasis-DE / LVermGeoRP (2026), dl-de/by-2-0, http://www.lvermgeo.rlp.de [Daten bearbeitet]" |
| Germany, Rhineland-Palatinate | `photo = true` with `rlp_dgm1` | LVermGeo RLP DOP20 | 0.2 m | 2023 at the Nurburgring | 25832 | WMS `geo4.service24.rlp.de/wms/rp_dop20.fcgi`, layer `rp_dop20`, JPEG | 10000 px (fetched at 2500); ~5 B/m^2 | dl-de/by-2.0, as above |
| Worldwide (the fallback) | `copernicus_glo30` | Copernicus DEM GLO-30: a **surface model** (TanDEM-X radar, 2011-2015: woods and buildings in it); no separate ground model, so no scenery | 1 arc-second (~30 m), resampled to 10 m | 2011-15 | lat/lon (4326), PixelIsPoint, EGM2008; put on the UTM zone of the bbox's centre (northern formulas; negative northings south of the equator) | `copernicus-dem-30m.s3.amazonaws.com/Copernicus_DSM_COG_10_{N|S}{lat}_00_{E|W}{lon}_00_DEM/<same>.tif` (1 deg COGs): the header (64 KB) then only the 1024 px tiles round the box, by HTTP Range | ~1-2.7 MB a 1024 px tile; a circuit needs one or two | "© DLR e.V. 2010-2014 and © Airbus Defence and Space GmbH 2014-2018 provided under COPERNICUS by the European Union and ESA; all rights reserved" |

Notes:

- IGN's GeoTIFF answers on UTM name their CRS only in the citation
  (GeoKey 3072 = 32767, GeoAscii `EPSG:32631|`); `geotiff.rs` reads the
  code from there. Heights are above NGF-IGN69. The photo's flight date
  per departement is on the WFS (`data.geopf.fr/wfs/ows`, type
  `ORTHOIMAGERY.ORTHOPHOTOS.GRAPHE-MOSAIQUAGE:graphe_bdortho`, fields
  `dep`, `date_vol`, `res`).
- IGN's photo is duller than PDOK's (white lines 150-200 bright, dry
  verges barely warm): it has its own asphalt-ness band
  (`photo::asphaltness_ign`). The kerb finder (`kerbs.rs`) still uses
  PDOK's paint levels, so it misses many of IGN's paler kerbs.
- Rhineland-Palatinate's DOP20 is as colourful as PDOK's, and its band
  and edge levels are PDOK's; its kerbs are paler (the red at most
  (210, 127, 121), mostly pink mixed with white in the 0.2 m pixels; the
  white 165-210), so the kerb finder has its own levels for it
  (`kerbs::RLP_LEVELS`). The DGM1 leaves out bridge decks: where the lap
  crosses a road on a bridge (three times at the Nurburgring, 6-8 m
  above the road), `bridges = true` fills the ground under the deck the
  DOM1 shows (`decks.rs`). OpenStreetMap tags the Nurburgring's pit lane
  `raceway=pitlane`; the lap and pit finders take both spellings.
- GLO-30 (`copernicus_glo30`) works anywhere between 80 S and 84 N. A
  recipe names it without a zone; `Source::located` puts it on the UTM
  zone of the bbox's centre and takes the photo (where on the same zone)
  and time zone of the national source whose region holds the bbox
  (else no photo, and the time zone of the bbox's centre from `zones.rs`'s
  boxes, APE-419: the Americas, Japan and East Asia, Australia, the
  Middle East; UTC where none holds it). Its 10 m grid is coarse terrain for the
  build (APE-174: bank not measured, heights despiked and smoothed).
  How good it is, against LiDAR along the built centrelines (same lap,
  same photo edges; offset removed): Magny-Cours (open country) RMS
  0.44 m, max 1.92 m, relief 30.3 m against 30.5 m (offset -0.49 m,
  EGM2008 against NGF-IGN69); the Nurburgring GP (woods, cuttings,
  bridges) RMS 0.43 m, max 1.81 m, relief 56.3 m against 56.0 m (offset
  -0.11 m against DHHN2016).
- The far land (`[far]`, APE-418): the Environment Agency's and AHN4
  scale their own ground and surface down on the server; every other
  source takes GLO-30 for it (`Source::far_source`), its blocks round the
  box (12 km: one or two 1024 px blocks a file, 2.7 MB at Magny-Cours, 6.5
  MB at the Nurburgring) resampled onto the track's own UTM grid, one
  GeoTIFF for both (`[far] dtm`; `cell` must be 10). Across a whole degree
  the posts of both files are interpolated (the Nurburgring's box crosses
  7 E). A surface model gives no ground under the woods and no canopy, so
  `far::woods_from_land_use` takes OpenStreetMap's woods: the ground a
  depth under the model in them (tapered over 20 m at their edges), the
  canopy that depth in them alone (no lone trees, hedge trees or roof
  heights; the far file says `woods_only`). The depth and the datum's
  offset are measured against the track's LiDAR ground where they meet,
  and within its box the ground is the LiDAR's own (cell means, blended
  over 200 m): Magny-Cours (NGF-IGN69) open land -0.69 m, RMS 0.78 m
  about it over 28,180 cells; no mapped wood meets its LiDAR, so the
  depth is the default 10 m. The Nurburgring (DHHN2016) open land -0.21
  m, RMS 1.99 m (hillsides, cuttings); in its woods GLO-30 stands a
  median 10.2 m over the DGM1 (RMS 7.0 m) over 33,439 cells. The credits
  say so (`terrain::Source::far_credit`).

## Checked, not supported yet

| Region / circuit | Data | Res. | Grid | Endpoint | Gap |
|---|---|---|---|---|---|
| Wallonia (Spa) | MNT / MNS 2021-2022 | 0.5 m | Lambert 72 / 2008 | ArcGIS `RELIEF/WALLONIE_MN{T,S}_2021_2022/MapServer` | pictures only (no floats by bbox); full data by a Geoportail download request |
| Wallonia | ORTHO_LAST and yearly orthophotos | 0.25 m | 31370, served on 32631 | ArcGIS `IMAGERIE/ORTHO_LAST/MapServer/export` or its WMS, JPEG | none in the reader (baseline 4:4:4); needs a photo service entry. SPW conditions |
| Germany, BW (Hockenheim) | DGM1 by WCS; DOP20 WMS | 1 m (whole metres), 0.2 m | 25832 | `owsproxy.lgl-bw.de` | the WCS answers uint16 whole metres; no open DSM |
| Spain | IDEE MDT 5 m WCS; PNOA orthophoto WMS | 5 m; 0.15-0.25 m | 25830/25831 | `servicios.idee.es/wcs-inspire/mdt`, `www.ign.es/wms-inspire/pnoa-ma` | 2 m MDT / MDS only as CNIG downloads. CC BY 4.0 |
| Catalonia | ICGC orthophoto 25 cm | 0.25 m | 25831 | `geoserveis.icgc.cat/servei/catalunya/orto-territorial/wms`, 4096 px | terrain only 5 m by WCS (ASCII grid). CC BY 4.0 |
| Austria, Styria | ALS DGM / DOM 1 m; basemap.at orthophoto | 1 m; ~0.2 m | 3035 tiles; 3857 WMTS | data.steiermark.gv.at; basemap.at | 50 km tiles; web-mercator tiles. CC BY 4.0 |
| USA | 3DEP DEM (no DSM); NAIP Plus photo | 1 m; 0.3 m | UTM (326xx) | `elevation.nationalmap.gov/arcgis/rest/services/3DEPElevation/ImageServer/exportImage` (LZW floats, 8000 px); NAIP ImageServer (4000 px) | 3DEP reads today; no surface model for scenery. Public domain |
| Switzerland, Denmark, Japan | swissALTI3D / swissSURFACE3D / SWISSIMAGE; DHM 0.4 m (token); GSI 5 m | | | | no circuit to build yet |

England's aerial photography (APGB) is not open; the Environment
Agency's LiDAR intensity takes its place there.

## Adding a source

1. **Terrain** (`terrain.rs`): a `Source` variant (its recipe name in
   `NAMES`, beside it in `BY_NAME`), and its arms: `grid`, `region` (the bbox check),
   `dtm` and `dsm` (URL and size estimate), `datum`, `licence_line`,
   `credits`, `licence`, `scenery_credit`, `time_zone` (a new IANA name
   also goes into `apex_render::sun::ZONES` with its summer time). A server
   that caps the request size: `tiled` and `tile_*` (tiles fetched and
   assembled in `fetch::fetch_mosaic`); files named by tile rather than
   answers to a box: `align` and a name lookup (`rlp.rs`). Rows of
   points instead of a raster: see the Wallonia profile path. Big
   cloud-optimised files: `by_ranges` (`copernicus.rs`, HTTP Range over
   `geotiff::Header` and `Blocks`). Far land: `far_source` (its own
   scaled grids, else GLO-30 on its UTM zone), `far_coverage` and
   `far_credit`.
2. **Grid** (`grid.rs`): only if the data is not on a grid it has (the
   server may reproject: IGN's does).
3. **Reader** (`geotiff.rs`, `jpeg.rs`): ask for one small tile first and
   read it with `geotiff::Raster::read` (compression, predictor, CRS key).
   Keep a few-hundred-byte real answer in `tools/track-import/testdata`
   with a test.
4. **Photo** (`photo.rs`): a `Service` variant (WMS, layer, CRS, fetch
   cell, bytes a square metre, credits, licence), `terrain::Source::photo`
   for the terrain source it goes with, and its asphalt-ness band and
   `EdgeTuning` once the band has been looked at
   (`out/track-import/<id>/photo_band.png`, `photo_closeups.png`), and
   its kerbs' colour levels (`kerb_levels`) once `kerbs.png` has.
5. **Recipe** (`data/tracks/import/<id>.toml`): `terrain = "..."`, the
   lap's OpenStreetMap ways, `photo`, notes with every source and licence,
   a `[library]` table. `fetch --dry-run`, fetch, build, read the
   overlays and `report.txt`, then `drive lap 3 --track <id>` for each
   car's robot lap window (`[[robot_lap]]` in `data/targets/<car>.toml`).
