# The ground under bridge decks the lap crosses is filled from the surface model

- Status: accepted
- Code: `tools/track-import/src/decks.rs` (`find`, `fill`, `bridge`, `ABOVE`, `MAX_LENGTH`, `ON_LINE`, `MIN_DROP`, `FLANK`, `FLANK_MAX`, `GAP`, `REACH`)
- Issues: APE-417

## Context

A LiDAR ground model (DTM) leaves bridge decks out, so where the lap
crosses a road on a bridge the ground along it drops to the road below:
at the Nurburgring 7-8 m over some 40 m, twice (the lap crosses the
B258's cutting by the Mercedes-Arena on both its carriageways). The
despike (`build-despike.md`) is for dips of decimetres over a few
metres; these are far deeper and longer than any window that keeps real
crests and dips.

## Decision

The surface model (DSM) has the deck. Along the outline every metre, a
deck is a run where the surface stands over 1.5 m above the ground, at
most 150 m long, whose surface keeps within 0.6 m (median) of the
straight line between the ground at its ends, and whose ground drops at
least 2 m below that line. A run is widened along its flanks (up to
15 m) to where the surface comes within 0.3 m of the ground, so the line
is drawn from the abutments, not from part-way down the cutting's slope.
Gaps under 4 m in a run are closed (a lamp post's shadow, a seam).

A footbridge or gantry over the track (the surface high above a ground
that does not dip) and trees overhanging it (a canopy far above the
line) are not decks.

Each deck's ground is raised (never lowered) to the line out to 14 m
from the outline: half the widest asphalt, the build's cross-section
reach and a margin. The heights the build measures there are the deck's.

## Consequences

Only with the recipe's `bridges = true`, and only where there is a
surface model.
