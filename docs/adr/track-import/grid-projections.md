# OpenStreetMap is put on the terrain's grid with Helmert shifts and textbook projections, not the national correction grids

- Status: accepted
- Code: `tools/track-import/src/grid.rs` (`Grid`, `TransverseMercator`, `ObliqueStereographic`, `RD_NEW`, `wgs84_to_osgb36`, `wgs84_to_amersfoort`)
- Issues: APE-174, APE-312

## Context

OpenStreetMap is on WGS84 latitude and longitude; each terrain source is
on a projected grid. The exact national transforms use correction grids
(OSTN15, RDNAPTRANS 2018).

## Decision

- **British National Grid** (EPSG:27700): a seven-parameter Helmert
  shift from WGS84 to OSGB36 and the OS transverse Mercator projection,
  both from the OS guide "A guide to coordinate systems in Great
  Britain" (table 4; section C). Good to about 3-5 m: the exact OSTN15
  grid shift is not used.
- **UTM** on ETRS89 (EPSG:258xx; Italy's RDN2008 / UTM and WGS84 / UTM
  are the same projection): the same transverse Mercator series on
  GRS80. ETRS89 is taken as WGS84: they part by well under a metre in
  2026 (Europe drifts ~2.5 cm a year). The series is good to a
  millimetre within a few degrees of the central meridian, which every
  UTM zone and Great Britain's grid are.
- **RD New** (EPSG:28992): the oblique stereographic projection (EPSG
  method 9809, IOGP Guidance Note 7-2, 3.1.6) on Bessel 1841, reached
  from WGS84 by the inverse of EPSG:28992's usual Helmert shift
  (position vector: tx 565.417 m, ty 50.3319 m, tz 465.552 m,
  rx -0.398957", ry 0.343988", rz -1.8774", scale 4.0725 ppm). Inverted
  by negating the parameters, exact to well under a millimetre for
  rotations of a few microradians. Good to about a metre: the exact
  RDNAPTRANS 2018 correction grid is not used.

The importer measures and removes what is left by aligning the outline
to the terrain.

## Consequences

The tests check the OS guide's and IOGP's worked examples and
Zandvoort's corners against the published RD approximation (within half
a metre). A source needing centimetres would need the correction grids.
