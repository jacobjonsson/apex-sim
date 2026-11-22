# Laps are timed at interpolated line crossings, with track limits judged on all four tires' tread

- Status: accepted
- Code: `crates/track/src/timing.rs` (`LapTimer::update`, `forward`, `backward`, `LimitStatus`, `Invalidation`)

## Context

The lap timer must time laps and sectors, judge track limits as a race
would, and not be fooled by resets, reversing or the nearest-station
lookup flipping across an infield.

## Decision

**Sectors.** The lap is split at two lines across the track (`sectors`
in the track file, default thirds). Each crossing is interpolated
between steps, like the start/finish line.

**Track limits.** The track is the asphalt including its painted edge
line. A tire is beyond the limit when none of its tread touches the
track (its inner tread edge is past the line); the car is beyond when
all four tires are. Kerbs are outside the edge, so riding one with two
wheels is legal and with four is not. The first excursion of a lap
invalidates it; later ones are counted. Each spell off counts once per
lap; a lap started while off (over the line on the grass) counts it too.

**Validity.** An invalid lap is still timed and reported, but neither
its time nor its sectors count towards the best lap or best sectors.
Reversing over the start/finish line voids the lap in progress;
reversing over a sector line takes that sector back. A sector line never
crossed (the car got to the next sector some other way) invalidates the
lap.

**Crossings.** Progress is wrapped into [-L/2, L/2). Forward crosses a
line in (s0, s0 + ds]; backward in (s0 + ds, s0], the mirror: standing
on a line counts as past it. A jump of a quarter lap or more in one step
is not driving (a teleport, or the nearest station flipping across an
infield) and is ignored.

## Consequences

A teleport over a sector line leaves that line uncrossed, so the lap is
invalid.
