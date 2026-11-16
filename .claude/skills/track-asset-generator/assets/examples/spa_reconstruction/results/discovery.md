# Discovery: Circuit de Spa-Francorchamps

Location: 50.43693, 5.97013 (Circuit de Spa-Francorchamps, Circuitsp'Adventure, Stavelot, Verviers, Liège, Wallonie, 4970, België / Belgique / Belgien), country BE

Wikidata Q172851 (motorsport race track near Spa, Belgium): lengths [7003.0] m

OpenStreetMap: 35 raceway ways (3 pit-lane), 1 start/finish nodes, 100 grass edges, 483 barriers, 1087 buildings mapped.

| source | type | resolution | licence | redistribute | access |
|---|---|---|---|---|---|
| Service public de Wallonie (SPW) | LiDAR DTM (MNT 2013-2014) 1 m via profile service | 1.0 | CC BY 4.0 | yes (attribution) | track_import |
| OpenTopography | global DEMs (SRTM, ALOS, Copernicus) and many lidar collections | 30 | per dataset | per dataset | manual |
| ESA Copernicus Sentinel-2 | imagery 10 m | 10 | Copernicus Sentinel data terms: free, full and open (attribution) | yes (attribution) | manual |
| Poly Haven, ambientCG | PBR textures and models |  | CC0 1.0 | yes | manual |
| Sketchfab (CC-licensed downloads) | 3D track models |  | per model (CC BY, CC BY-SA, CC BY-NC...) | per model; NC licences forbid only commercial use; many 'track' uploads are rips from commercial games and must not be used | manual |
| Esri World Imagery | aerial imagery | 0.3 | Esri terms of use: viewing only | NO: publicly viewable, not licensed for derived datasets | reference |
| commercial racing simulators (iRacing, ACC, LMU, rFactor 2, ...) | laser-scanned track models |  | proprietary EULAs | NO: never extract, convert or ship | reference |
| OpenStreetMap contributors (via the Overpass API) | vector: raceway centrelines, grass edges, barriers, buildings, land use | mapping accuracy, typically 1-5 m | ODbL 1.0 | yes, share-alike: a track derived from it is ODbL | track_import |
| OpenStreetMap Nominatim | geocoder |  | ODbL 1.0 (results) | yes (ODbL) | tgen |
| Wikidata | facts: coordinates, official length, country |  | CC0 1.0 | yes | tgen |
| Wikimedia Commons | images: circuit maps, photographs |  | per file (CC BY, CC BY-SA, public domain...) | per file: read each file's licence | tgen |
| ESA / Copernicus (DEM GLO-30, AWS Open Data copy) | raster DSM (surface incl. trees and buildings) | 30 | Copernicus DEM licence: free use and redistribution with attribution | yes, with attribution | manual |

## Plan

Recipe: C:\Users\jacob\code\apex-sim\.claude\worktrees\ape-309-track-asset-generator\data\tracks\import\spa.toml (curated (in the repository, reviewed))
- terrain (SPW MNT 2013-2014 1 m, rows of heights every 2 m from the Profil service, written as a GeoTIFF): raw/spa/dtm_2m.tif (~121.7 MB (estimate)) https://geoservices.wallonie.be/arcgis/rest/services/GEOTRAITEMENT/Profil/GPServer/Profil/execute
- outline (OSM highway=raceway, Overpass JSON): raw/spa/osm_raceway.json (~208 KB (estimate)) https://overpass-api.de/api/interpreter
- edges (OSM landuse=grass, Overpass JSON): raw/spa/osm_grass.json (~625 KB (estimate)) https://overpass-api.de/api/interpreter

Downloads need the user's OK: `track-gen fetch DIR --allow-download`, or `track-gen reconstruct ... --allow-download`.
