# Far-land buildings and roads follow the ground of their own level of detail

- Status: accepted
- Code: `tools/drive/src/villages.rs` (`villages`, `Ground`, `road`, `building`, `bridge`, `ROAD_LIFT`, `FOOT`, `HOUSE`)
- Issues: APE-154, APE-160

## Context

The measured far land comes in two levels of detail (every sample near,
every `MEASURED_COARSE`th far) and in patches. OpenStreetMap's buildings
and major roads stand on it, and must neither float nor sink at either
level.

## Decision

- What stands on the far land follows the surface of its own level and is
  batched with that patch's ground (same patch and range), so they switch
  together.
- **Buildings:** a block over each footprint's rectangle, its foot `FOOT`
  (0.6 m) under the ground's lowest corner, its top the roof height over
  the ground's mean (at least half the height over its top on a steep
  slope). Under `HOUSE` (300 m^2) a pitched roof along its length, larger
  ones flat. Far, plain blocks, the smallest left out. No shadow, like the
  rest of the far land. Which stand, up to the circuit and on the track's
  own ground too, is `apex_track::horizon`'s (APE-160,
  `track/horizon-far-land-model.md`).
- **Roads:** a ribbon as wide as the carriageway, cut by the ground's
  triangles at its level, each piece lying on its triangle's plane
  `ROAD_LIFT` (0.15 m near, 0.4 m far) over it: it follows the ground
  exactly, through a cutting's creases as on the flat. Where a cell reaches
  into the track's own ground, the roads lie on its triangles as drawn
  (corners moved onto that ground's edge), so they run on to it (APE-160).
- **Bridges** (APE-160): a road at its deck's height from the far file
  (the LiDAR surface over it), its ends on the roads' ground and never
  under it, on a concrete slab with parapets.

## Consequences

Any change to how `horizon` triangulates or patches the far land must be
matched in `Ground::height` and `Ground::cell_triangles`.
