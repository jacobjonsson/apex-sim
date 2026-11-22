# Wallonia's terrain is fetched as rows of heights from its profile service

- Status: accepted
- Code: `tools/track-import/src/profile.rs` (`batches`, `request`, `place`, `raster`, `MAX_SAMPLES`, `CELL`), `tools/track-import/src/fetch.rs` (`fetch_profiles`)
- Issues: APE-199

## Context

The Service public de Wallonie serves its LiDAR terrain models only as
map pictures and as whole-province downloads (45 GB for Liège). Its
`GEOTRAITEMENT/Profil` geoprocessing service returns the heights of its
1 m terrain model (MNT 2013-2014) along lines, at a chosen spacing, on
whatever grid the lines are given in (the server shifts the datum to
Belgian Lambert 72 and back; checked against a hand calculation to 2 mm
and against the MNT's own pixels).

## Decision

The terrain is fetched as a grid of rows: one line per row of pixel
centres, sampled every 2 m, a batch of whole rows per request. The server
fails a request of about 100,000 samples or more; batches stay under
50,000 (a row longer than that still goes, alone). Each answer vertex is
placed by its own easting and northing, not by its order (rows can come
back in another order, with the reprojection's sub-millimetre noise). A
server error is retried: when busy it says no more than "Unable to
complete operation". An answer that does not fit the grid is not
retried. The result is written as a GeoTIFF the build reads like any
other terrain; the fetch fails if over 0.5 % of the grid has no height.

## Consequences

Many requests per circuit (Spa: 1.4 M samples, ~83 MB of answers). No
surface model, so no measured scenery.
