# The nearest station is found from columnar centres with a grid and a proven narrow window, equal to the plain scan

- Status: accepted
- Code: `crates/track/src/nearest.rs` (`StationCentres`, `nearest`, `nearest_near`, `nearest_anywhere`, `scan_all`, `HINT_REACH`, `NEAR_REACH`, `CELL`, `MARGIN`)
- Issues: APE-394

## Context

`Track::locate` runs several times every physics step (the lap timer,
the robot, its marshal). The answer feeds the simulation, so a faster
lookup must give exactly the answer the plain scans gave.

## Decision

**Layout.** The stations' centres are columns of their own: 16 bytes a
station rather than a whole `Station`.

**Unhinted.** A grid of the centres (`CELL` = 8 m: a few metres of
centreline in a cell, two runs where the track passes itself, so a point
on the track settles in the 3 x 3 cells round it) searched in growing
squares round the point's cell until no station outside the square can
be as near as the best found.

**Hinted.** A narrow window first (`NEAR_REACH` = 16 m either side of
the hint, far enough for the car's next position and for its wheels
round its own station). A station outside it but inside the full window
(`HINT_REACH` = 60 stations) is at least `clear[h]` from the hint's
centre (precomputed per station), so at least that less the point's
distance from the hint from the point: when the narrow window's best is
nearer than that, it is the full window's best. Else the full window is
scanned. `clear` is minus infinity when the window wraps onto itself
(fewer than 2 x 60 + 1 stations), so the narrow window is never trusted
there.

**Exactly the plain scan.** Both choose the station the reference scans
choose: the least squared horizontal distance computed in the same
arithmetic (ties must stay ties), and among equal distances the first in
the scan's order (the narrow window is a run of that order; the grid
lists each cell's stations in index order). Comparisons are strictly
less, so the first of equals stays, and NaN never wins (`total_cmp`
ranks it last). A distance bound rules a station out only when it is
farther by more than `MARGIN` = 1e-6 m, beyond the rounding in distances
of a few kilometres (~1e-12 m).

## Consequences

Tests hold the lookup to the scans with many exact ties. Any change to
the distance arithmetic must change the scans the same way.
