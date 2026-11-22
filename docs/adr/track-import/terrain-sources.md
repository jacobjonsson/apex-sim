# French terrain is asked for on UTM 31N, and national sources are matched in a fixed order

- Status: accepted
- Code: `tools/track-import/src/terrain.rs` (`Source::IgnLidarHd`, `Source::region`, `Source::located`, `NATIONAL`)
- Issues: APE-416, APE-419

## Context

IGN's LiDAR HD is stored on Lambert-93 and served from the
Geoplateforme's raster WMS (WMS-R GetMap as a GeoTIFF of floats; there
is no WCS), which reprojects to any CRS asked for. `grid` has no conic
projection. A worldwide source (Copernicus GLO-30) takes the photo and
time zone of the national source whose region holds the bbox, and the
regions are rough boxes that overlap.

## Decision

- IGN's terrain is asked for on WGS84 / UTM 31N, so the terrain, IGN's
  photo and OpenStreetMap meet on a grid `grid` already has. Lambert-93
  would spare the server's resampling, a sub-cell shift at 0.5 m that the
  build's 2 m samples do not see, but needs a conic projection. The
  region is metropolitan France within UTM 31, 0 to 6 E (Corsica is in
  zone 32): Paul Ricard (5.8 E) is inside; Pau or Nogaro, west of 0,
  would need another zone.
- A worldwide source looks for its national source in the order IGN,
  Rhineland-Palatinate, AHN4, Wallonia, Lombardy, the Environment Agency:
  France before the Environment Agency's box, which reaches over the
  Channel.

## Consequences

A French circuit outside 0-6 E cannot use IGN's source until `grid` or
the region changes.
