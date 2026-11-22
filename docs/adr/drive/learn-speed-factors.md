# The robot learns a speed factor per 50 m stretch from what it saw there each lap

- Status: accepted
- Code: `tools/drive/src/learn.rs` (`Learning`, `Sight`, `STRETCH`, the trouble, easy and step constants, `Learning::ceiling`)
- Issues: APE-233, APE-442, APE-318

## Context

The speed profile is planned before the robot drives, and the car never
quite drives it: most of a lap's gap to its prediction is in the braking
zones and slow corners, where the controller runs behind the plan with the
front far from its peak.

## Decision

The robot keeps a speed factor per stretch of `STRETCH` (50 m) and, at the
end of each lap, moves each stretch's factor by what it saw there:

- **down** by `DOWN` (0.015 of the planned speed) where it got into
  trouble: the front slid past its peak slip by `FRONT_OVER`, the rear
  stepped out by `REAR_BAD`, a wheel locked to `LOCK_BAD`, the car ran
  `ERROR_BAD` off its line or its outer tires came within `EDGE_BAD` of
  the edge. Each counts only when also worse than on the first lap it
  learned there, at the planned speed (where it ran wide at that speed
  already, slowing down does not help it, it only sinks the factor), or
  past `EDGE_WORST` in any case. The stretch before goes down by half as
  much: the trouble is often the braking into it.
- **up** elsewhere by `CATCH_UP` times the share of the time it lost to
  the plan there (at most `CATCH_UP_MAX` a lap), and by `UP` more where it
  stayed well inside every limit (the `*_EASY` ones).
- Time flat out does not count as lost: asking for more speed cannot make
  a car at full throttle faster. A stretch driven flat out for more than
  `FLAT_OUT` of it learns nothing (APE-442: on Zandvoort's straight before
  T8 the factor rose 1.5 % a lap and, the factor being smooth along the
  lap, moved the braking point into T8 later each lap until the car left
  the track).

The factor stays within `FACTOR_MIN` .. `FACTOR_MAX` and never past the
plan's ceiling (`Learning::ceiling`: the plan's `learn_ceiling`, from the
car's grip over the plan's pace, APE-442). A factor f asks for about f^2
of the grip the plan was made at:

```text
grip asked ~ f^2 * grip planned
```

so a plan made at the car's own grip learns only down.

A stretch where traffic, a flag, the grid or the cool-down changed what
the robot did, or one it drove only partly (the first and last entered in
a lap, or one entered twice), learns nothing that lap; nor does the first
lap from rest. The factor is linear between the stretches' middles, so it
is smooth along the lap.

## Consequences

Everything comes from the car's own state, so a replay drives the same
laps again. The entered-stretch list is allocated with room for twice a
lap's stretches, so seeing a stretch never grows it mid-lap (APE-318).
