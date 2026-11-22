# Far land from one surface model takes its woods from the land use, measured against the track's LiDAR

- Status: accepted
- Code: `tools/track-import/src/far.rs` (`woods_from_land_use`, `SurfaceModel`, `SEE_THROUGH`, `WOOD_DEPTH`, `WOOD_EDGE`, `OPEN_MIN`, `WOODS_MIN`, `NEAR_BLEND`)
- Issues: APE-418, APE-427

## Context

Every source but the Environment Agency's and AHN4 has no coarse far
grids of its own; the far land then comes from Copernicus GLO-30, one
radar surface model for both ground and surface. Over open land it is
the ground. Under a mapped wood it stands on the canopy (the radar sees
the crowns, partly through them), and at 30 m it cannot tell lone trees,
hedges or roofs from the ground.

## Decision

- Over open land the model is the ground. Under a mapped wood the ground
  is taken a depth under it, tapered over `WOOD_EDGE` (2) fetched cells
  either side of the wood's edge (the 30 m posts smear the edge); the
  canopy is that depth, in the woods alone.
- Where the track's LiDAR ground shares cells with the model (at least
  `OPEN_MIN`), the model is measured against it: its offset over open
  land (EGM2008 against the national datum, and the radar's bias) is
  taken off all of it, and the depth is the median over the cells inside
  woods. Else the depth is `WOOD_DEPTH`, 10 m, and nothing is moved
  (APE-418: the Nurburgring's DGM1 measured GLO-30 a median 10.2 m over
  the ground in 33,439 cells of the Eifel's woods; at Magny-Cours no
  mapped wood meets the LiDAR).
- Where the track's LiDAR ground reaches, the ground is its own (the
  mean over each cell), blended into the model's over `NEAR_BLEND`
  (200 m) inside its edge: the far land meets the track's ground as
  measured.
- Where the radar sees through the woods, standing under `SEE_THROUGH`
  (0.5) of the canopy the track's LiDAR surface measures in the cells
  they share, the canopy is the LiDAR's median there, over the ground
  the radar shows (APE-427: Paul Ricard's pines and holm oaks, GLO-30
  0.5 m over the LiDAR ground where the LiDAR surface stands 6-12 m).
  The Eifel's woods (10.2 m), and anywhere the radar sees the crowns,
  keep its own canopy.
- No lone trees, hedge trees or roof heights (guessed); the far file
  says `woods_only`.

## Consequences

Woods OpenStreetMap does not map are ground. The depth and offset are
only as good as the cells the LiDAR shares with the model.
