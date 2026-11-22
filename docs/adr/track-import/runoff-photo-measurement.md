# Run-off is measured in the aerial photo as gravel or paving reaching out from the kerbs

- Status: accepted
- Code: `tools/track-import/src/runoff.rs` (`measure`, `gravel`, `paved`, `shade`, `zone`, `Owners`, `LEAD`, `GAP_ACROSS`, `RUN_FILL`, `VERGE_FLAT`, `BARRIER_CLEAR`, `BARRIER_BRIDGE`)
- Issues: APE-356

## Context

OpenStreetMap maps no `surface=gravel` or run-off areas at Zandvoort. The
track file's run-off zones have one depth each and widen at 45 degrees
from their ends, and the track's verges stop halfway to another part of
the lap and at a bend's inner limit.

## Decision

- Each station side reads the photo every 0.2 m out to 80 m and sorts
  each pixel: gravel is pale (brighter than sunny asphalt, about 160),
  not bluish (the washed stones are buff to grey), unsaturated (straw
  and dry grass are more so) and not as white as paint or boards; at
  Zandvoort the traps read about (210, 207, 191), (226, 222, 214) and,
  dirtier, (193, 181, 167). Paved is grey like the track (the edge
  search's asphalt-ness) and not green (grass in shade reads as cold as
  asphalt). Shade is dark and bluish and neither starts nor ends
  run-off. Classes go by majority over 2 m along the lap.
- A station side has run-off where gravel or paving starts within 4 m of
  the kerb strip (a strip of grass, a drain or paint between). It runs
  out while gaps stay under 2 m (shade 4 m), and stops 0.5 m short of an
  OpenStreetMap barrier (gaps in the mapped barriers up to 60 m bridged
  where it stands about as far out either side), halfway to another part
  of the lap or to the pit lane, or at the photo's edge. It must be
  gravel or paving over 70 % of it (not a sandy verge with weeds).
- "Another part of the lap" is stations more than four times the grass
  verge's reach apart along it, as the track's own verges take them (a
  hairpin's legs are two parts).
- A zone is a run of one surface along one side (each station's surface
  the majority over 8 m, short islands of one in the other taken by it),
  gaps up to 8 m closed, at least 12 m long. Its depth is the median of
  its stations', no less than the grass verge's flat (3 m): a narrower
  zone would move the verge's slope in towards the track.

## Consequences

A trap whose depth varies along it is approximated by one depth;
`runoff.txt` gives each zone's measured area beside the track's.
OpenStreetMap's `natural=sand` areas are checked against the gravel
found and reported, not used.
