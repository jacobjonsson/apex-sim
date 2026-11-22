# The minimum-curvature line is refined towards minimum time by local bumps with an incremental speed profile

- Status: accepted
- Code: `crates/track/src/min_time.rs` (`RacingLine::minimum_time`, `Work::try_bump`, `corners`, `CORNER_RADIUS`, `HALF_LENGTHS`, `GAIN`)
- Issues: APE-20, APE-232

## Context

A minimum-curvature line is not the fastest: where the car is
power-limited (out of a slow corner onto a long straight) a tighter exit
that gets on the power earlier wins, and where it is grip-limited a
wider, rounder corner does. A global blend with the shortest path made
every track slower (APE-20).

## Decision

The change is local: the line is moved across in smooth bumps round each
corner, one at a time, and a bump is kept when the predicted lap time
falls (by at least `GAIN` = 1e-4 s), and tried again while it helps.

**Bumps.**

```text
offset += A (1 - x^2)^3   for |x| < 1   (x: distance from the centre / half length)
```

Its slope and second derivative are zero at the ends, so the line's
curvature stays continuous. Each corner (a peak of the line's curvature
tighter than `CORNER_RADIUS` = 250 m; peaks closer than 40 m are one) is
tried with bumps of three half lengths (120, 60, 30 m), centred on the
entry, the apex and the exit, either way across, at amplitudes from 1 m
down to 0.25 m; offsets stay inside the band the line was planned in.

**Cost.** A whole speed profile takes 10-30 ms, too slow for hundreds of
tries per track. A bump changes the line's geometry only over its own
length (and the few stations the curvature and grade are measured over),
so the profile is updated there exactly, as a full one would be: the
backward (braking) pass from the end of the bump back until it meets the
old profile again (speeds equal to 1e-9 m/s), the forward pass from there
on until it does the same. Most tries touch a few hundred stations. The
result is checked against a whole profile at the end, and the
minimum-curvature line kept if it is not faster.

## Consequences

The refined line is never slower than the line it starts from. The
incremental update must stay the same passes as `speed_profile`; a test
holds it to the whole profile's change in lap time.
