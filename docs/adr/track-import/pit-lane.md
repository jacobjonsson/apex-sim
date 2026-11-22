# The pit lane is OpenStreetMap's longest pit chain between lap nodes, kept clear of the lap and the garages

- Status: accepted
- Code: `tools/track-import/src/pit.rs` (`find`, `build`, `END_BLEND`, `END_TAPER`, `MEASURE_FROM_ENDS`, `WALL_ROOM`, `BUILDING_CLEAR`, `MIN_WIDTH`, `DEFAULT_WIDTH`)
- Issues: APE-100

## Context

OpenStreetMap maps the pit lane as raceway ways tagged
`raceway=pit_lane` (or `pitlane`: the Nurburgring's) or with "pit" in the
name, drawn in driving order from a node of the lap (the entry) to
another (the exit). Its line can lie right against the lap's asphalt.

## Decision

1. **Ways:** chains of pit ways from a lap node to a lap node, walked
   way to way; the longest chain is the lane (a recipe can list the ways
   instead).
2. **Centreline:** projected, resampled every metre and smoothed (sigma
   3 m); each end moved onto the built lap's centreline (the lap's was
   moved onto its asphalt's middle), the move fading out over 20 m.
3. **Width:** the edges either side in the LiDAR intensity or the photo,
   as for the lap, at least 40 m from the ends (nearer, the lap's asphalt
   lies beside): the median of the two-sided widths (5-20 m), or the
   recipe's, or 10 m. Only the width is measured, not the centre: beside
   the lap the lane's near edge is often the lap's asphalt, with only a
   thin wall between that the intensity does not show. Over the last
   25 m at each end the lane narrows to fit on the lap's asphalt
   (0.2 m inside its edge), as the track requires of its ends.
4. **Room beside the lap:** where the lane runs alongside the lap, its
   near edge stays `WALL_ROOM` (1.7 m) from the lap's asphalt: the grass
   the track keeps beside its asphalt (0.5 m), the lane's grass skirt the
   pit wall stands at (1 m) and a margin. The lane is pushed away where
   the map has it closer (at Brands Hatch the real lane is right against
   the straight, a thin wall between); the push fades in and out where
   the lane leaves and rejoins, and only its middle counts (towards its
   ends it may run beside the lap as a merging lane). Then its far edge
   comes in where a mapped building (the garages) stands closer than
   1.5 m (its 1 m grass skirt and a margin), to 5 m wide at most.
5. **Heights:** the ground along the centreline (the mean of five
   samples across 3 m), smoothed with sigma 3 m, or two cells of coarse
   terrain. The track blends the lane into the lap's surface where they
   meet.

## Consequences

A lane mapped against the straight is built further out than it is.
Where no chain joins two lap nodes there is no pit lane.
