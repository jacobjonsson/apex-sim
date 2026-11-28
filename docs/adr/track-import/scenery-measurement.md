# The scenery's buildings and trees are measured in the LiDAR canopy height

- Status: accepted
- Code: `tools/track-import/src/scenery.rs` (`build`, `TREE_MIN`, `ROOF_MIN`, `SMOOTH`, `ROOF_SHARE`, `BUILDING_MIN_AREA`, `BUILDING_FILL`)
- Issues: APE-357, APE-456

## Context

The first-return surface (DSM: tree tops, roofs) minus the ground (DTM)
is the canopy height, read on a 1 m grid over the heightmap's extent.
OpenStreetMap maps building footprints, not all of them.

## Decision

- **The grid** is laid on the surface model's own pixels, not on the
  track's frame: its points sit on the DSM's pixel corners, so with
  AHN4's 0.5 m pixels each 1 m cell reads the mean of the four pixels in
  it. Laid from the start line, the grid fell somewhere else on the
  pixels whenever the start moved, and moving it 0.3 m changed hundreds
  of Zandvoort's trees (1232 -> 1412, only 566 within 0.5 m).
- **Mapped buildings** (`building=*`) are as tall as the 80th percentile
  of the canopy height inside them, and dropped where the LiDAR shows
  nothing there (gone, or not yet built). Grandstands are drawn as such;
  but the sim builds a grandstand as its footprint's smallest box, so a
  curved one that would reach onto the track that way (the Nurburgring's
  Mercedes-Tribune, round the arena) stays a building of its own shape.
- **Unmapped buildings** are smooth raised patches (roofs are planes,
  crowns are not): cells over 2.5 m whose second differences stay under
  0.25 m over 75 % of a 5 x 5 window, in patches of 40 m^2 or more that
  fill most of their smallest bounding rectangle, which becomes the
  building.
- **Trees** are local maxima of the smoothed canopy above 3 m, off the
  roofs, in a window that grows with the tree (1.5 m + 0.15 m per metre
  of height, held to 2-5 m: tall trees' crowns are wider). The crown's
  radius is where the canopy falls to half the top's height, averaged
  over eight directions. In a wood the crowns touch and the half-height
  rule reads them narrow (the canopy between two tops dips less than
  that), so each crown reaches at least 0.55 of the way to its nearest
  neighbour.
- **Barriers** come from `barriers` (`barriers-detection.md`). Hedges
  are left to the LiDAR: they come out as rows of small trees.

## Consequences

Nothing is placed within 10 m of the heightmap's border, where it fades
to z = 0. The placed scenery (guard rails along the verges, pits,
gantry) is added when the sim loads the file.
