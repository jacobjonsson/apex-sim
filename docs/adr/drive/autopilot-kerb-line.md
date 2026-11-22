# The robot's line may run onto a kerb: its band widens only where there is one, ramped at the kerb's ends, and is the default line to the bit without kerbs

- Status: accepted
- Code: `tools/drive/src/autopilot.rs` (`kerb_widening`, `KERB_RAMP`, `KERB_SHARE`, `Plan::using_kerbs`, `Plan::widened`); `crates/track/src/racing_line.rs` (`RacingLine::minimum_curvature_within`); `crates/track/src/min_time.rs` (`RacingLine::minimum_time_within`); `tools/drive/src/app/venue.rs` (`--kerbs`); `tools/xtask/src/envelope.rs` (`lap_kerbs`, `KERB_ONTO`)
- Issues: APE-377, APE-444

## Context

The robot's default line keeps a margin inside the asphalt's edges, so
it never touches a kerb, and the FF1600's FFB baseline had no kerb
strikes in it. `drive lap|preview --kerbs M` has it race on Zandvoort's
real kerbs.

## Decision

- **Where**: the line's band widens only at stations with a kerb, on
  that kerb's side, given as `[right, left]` metres per station. Empty
  means nowhere.
- **How far**: enough to put the wheels on the kerb's side `onto` = M
  past the asphalt's edge, at most `KERB_SHARE` (half) of the kerb's
  width. The band's own margin was there for the robot's tracking error,
  so that error comes out of `onto`.
- **Ramps**: the widening ramps in and out over `KERB_RAMP` (10 m) at
  each end of a kerb, so the line does not step out where a kerb begins
  (with grass before it) or ends. A kerb all the way round has no ends.
- **The solvers** take a two-sided band: `minimum_curvature_within` and
  `minimum_time_within`, each station's band the offset from one bound
  to the other. With an empty widening they give the plain band's line,
  to the bit.
- **Learning**: the robot measures how close it came to the edge from
  the edge the plan may use: past the asphalt's, onto a kerb it may use.

## Consequences

- Without `--kerbs` the plan and the lap are unchanged, to the bit.
- The envelope's `lap_kerbs` case (`drive lap 3 --kerbs 0.4`, `KERB_ONTO`
  as far as `ff1600_kerb` takes the wheels) gives the rim torque's kerb
  split from Zandvoort's real kerbs. Its kerb steps are banded at least 1
  as a policy: a front wheel was on a kerb on every lap.
- The speed plan still counts a kerb as asphalt, so the kerb line is
  0.16 s slower than the default though planned 0.23 s faster (APE-444).
