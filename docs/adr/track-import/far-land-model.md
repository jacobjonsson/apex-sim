# The far land is measured from coarse ground and surface grids and OpenStreetMap's land use

- Status: accepted
- Code: `tools/track-import/src/far.rs` (`build`, `classify`, `fill`, `find_water`, `infer_unmapped`, `villages`, `deck`, `CELL`, `TREE_MIN`, `HEDGE_TREE_MIN`, `HEDGE_TREE_GAP`, `BUILDING_MIN`, `SLIVER_HALF`, `ROOF_RANGE`, `SEA_MIN`, `LAKE_MIN`, `ISLAND_MAX`, `SHORE_RISE`, `FIELD_WALL`, `FIELD_SPLIT`), `tools/track-import/src/terrain.rs` (`Source::far_coverage`)
- Issues: APE-130, APE-154, APE-160, APE-355, APE-427

## Context

`apex_track::horizon` drew made-up hills and fields kilometres round a
circuit. The recipe's `[far]` table names a grid box; the terrain source
serves its DTM and first-return DSM scaled down to 10 m on the server,
and OpenStreetMap the land use, woods, hedges, buildings and roads over
it.

## Decision

- **Ground:** every 20 m sample is the mean of the four 10 m DTM cells
  round it.
- **Land use:** the mapped areas (closed `landuse` and `natural` ways and
  multipolygons, even-odd so holes stay open) filled on the 10 m cells,
  biggest first so what is mapped inside another area wins; a sample
  takes the use most of its four cells have, and a tone hashed from the
  area's id.
- **Canopy:** surface minus ground, the mean of those of the four cells
  over 3 m (a lone tree in a hedge as well as a wood); none on built-up
  land (roofs).
- **Hedges:** the mapped `barrier=hedge` lines, and the trees in them:
  the canopy's peaks along the line over 5 m, at least 10 m apart.
- **Buildings** (APE-154): each footprint over 15 m^2 as its smallest
  rectangle, shrunk to the footprint's area (an L-shaped house a block of
  the same floor); its roof the median canopy inside it, or under a small
  one's middle; outside 2.5-40 m that is a garden or a tree, and the
  height is guessed from the floor area. A footprint a metre wide or less
  once shrunk (half width under 0.525 m, as the far file stores it in
  5 cm steps) is a wall or a shelter mapped as a building and is left
  out (APE-427: a 17 x 1 m one by Paul Ricard).
- **Roads** (APE-154): motorway, trunk, primary and secondary roads and
  their links, not in tunnels, with a width from class and lanes; on a
  bridge (APE-160) the deck from the surface between ground-level ends.
- **Unmapped land** (APE-160): split into fields by what bounds fields
  (mapped hedges and tree rows, major roads, canopy over 1 m: the hedges
  the LiDAR shows) and by a jittered grid about `unmapped.field` across:
  where hedges are not mapped and too low for the 10 m LiDAR the cells
  ran on for kilometres. The grid's seeds are on the National Grid, so
  the layouts of one venue split alike. Each field is grass when small,
  a paddock by a village, or rough in the LiDAR, else a crop or grass by
  a hash so the region's share of crops (`unmapped.arable`) holds.
- **Water** (APE-355): where the grids have neither ground nor surface
  (AHN4 leaves water out of both; a building has a roof). A gap of at
  least 1 km^2 reaching the box's edge is the sea at the recipe's
  `[far] sea` level (islands in it under 1000 m^2, a boat or a wave the
  LiDAR caught, are sea); a gap of at least 2000 m^2 elsewhere is a
  lake. The other gaps are filled from round about. AHN4's far grids are
  asked for nearest neighbour, so water and the ground under buildings
  stay without data for this to find. Unmapped land joined to the sea
  and under 3 m above it is its shore, sand (Zandvoort's beach rises
  about 3 m to the dunes' foot).

## Consequences

Sources without far grids of their own take Copernicus GLO-30 instead
(`far-surface-model.md`). The far file's format and frame, shared by
the layouts of one venue, are `track/far-measured-far-land-format.md`'s.
