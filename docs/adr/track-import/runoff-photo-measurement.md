# Run-off is measured in the aerial photo as gravel or paving reaching out from the kerbs

- Status: accepted
- Code: `tools/track-import/src/runoff.rs` (`measure`, `gravel`, `paved`, `shade`, `zone`, `modelled_area`, `Owners`, `PROFILE_STEP`, `BAND_MIN`, `LEAD`, `GAP_ACROSS`, `RUN_FILL`, `VERGE_FLAT`, `BARRIER_CLEAR`, `BARRIER_BRIDGE`)
- Issues: APE-356, APE-363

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
- Its depth along it (APE-363): every `PROFILE_STEP` = 4 m from end to
  end, the median of the stations' depths within `PROFILE_SPREAD` = 2 m,
  to the half metre, written as `[[s, depth], ...]` where the samples
  span more than `PROFILE_EVEN` = 2 m, else as the one median. 8 m
  samples left Masters' paving 11 % over the outline.
- A gravel zone's paved band: where a station's run starts with paving
  and its first gravel lies at least `BAND_MIN` = 1 m out with at least
  `BAND_FILL` = 60 % paving before it, the band reaches the first gravel;
  sampled like the depth, written as `paved` where any sample is 1 m or
  more (Masters' up to 10 m, Gerlach's 4 m).
- `runoff.txt` gives, per zone and corner, the photo's classed pixels,
  the outline (each run to its far end, the band as paved: what the
  track models; shade and grass gaps of up to 2 m inside a run are in
  it) and the track's areas, and the track against the outline. The
  track's areas leave out the kerb strip, as the photo's do.

## Consequences

At Zandvoort (APE-363) the track is within 10 % of the outline at every
corner but Mastersbocht's gravel (-14 %), the unnamed corners' gravel
(-11 %; both the 45-degree widening of the track's run-off) and Hans
Ernst (gravel -27 %, paving -59 %: the trap reaches past the chicane's
centre of curvature, which straight cross-sections cannot, APE-479).
OpenStreetMap's `natural=sand` areas are checked against the gravel
found and reported, not used.
