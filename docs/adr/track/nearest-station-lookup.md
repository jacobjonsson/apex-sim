# The nearest station is found from columnar centres with a grid and a proven narrow window, equal to the plain scan, and the lap distance is continuous between stations

- Status: accepted
- Code: `crates/track/src/nearest.rs` (`StationCentres`, `nearest`, `nearest_near`, `nearest_anywhere`, `scan_all`, `HINT_REACH`, `NEAR_REACH`, `CELL`, `MARGIN`); `crates/track/src/lib.rs` (`Track::locate`)
- Issues: APE-394, APE-376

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

**Continuous `s` and offset** (APE-376). `Track::locate` gives a lap
distance `s` and an offset that are continuous as the point moves.
Between two neighbouring stations' cross-sections, the point is the
share `w` of the way from one to the other that its distances past the
first and short of the second give, and `s` and the offset are that
share between the two stations' values. The neighbour taken is the one
on the point's side of the nearest station. Where the point is between
neither pair (far inside a tight bend, where the cross-sections meet),
it is located in the nearest station's frame alone.

Measured in the nearest station's frame alone, `s` and the offset jumped
where the nearest station changed, by about the offset times the turn
between stations: 0.38 m of `s` at 5.7 m out in Zandvoort's 27 m corner
at s 3041 m. The robot's throttle stepped (0.035 -> 0.255) and its
steering rate (1.4 -> 8.4 rad/s), and the contact patch's torsional
damping turned the rate step into a 1.1 N m step at the rim within 1 ms.

## Consequences

The lap timer, the robot and the marshal see a smooth `s`: Zandvoort's
lap 2 steering slew peak went 1127 -> 154 N m/s and p99 139 -> 67 N m/s.
A test moves a point 4 m either side of an oval's centreline in 1 cm
steps through its bends: `s` steps a little more than 1 cm outside a bend
and a little less inside, never a jump (in the nearest station's frame
it jumped 12 times the step).

Tests hold the lookup to the scans with many exact ties. Any change to
the distance arithmetic must change the scans the same way.
