# The road surface is fitted robustly, and its cross-section as a piecewise-linear profile

- Status: accepted
- Code: `tools/track-import/src/build.rs` (`robust_line`, `fit_profile`, `ROBUST_ABOVE`, `PROFILE_KEEP`, `PROFILE`)
- Issues: APE-358

## Context

The plane fitted across the asphalt at each station is thrown off where
something else is inside the fitted width: an earth bank, a wall, a pit
lane at another height. The plane also averages away a banking that
steepens to the outside.

## Decision

- Where the plane leaves over 0.2 m RMS, the station is refitted on the
  samples that agree with the dominant plane: start from the
  least-median-of-squares line through two samples (it stands up to
  almost half the samples being off the road), keep the samples within
  2.5 x the median absolute residual (at least 0.05 m) of the current
  fit, and refit until the kept set settles. Refused when fewer than
  half would be kept.
- The cross-section profile is the samples' heights off the plane
  (those within 0.15 m of it after a robust refit), fitted by least
  squares with a line straight between `apex_track::PROFILE_KNOTS`
  places evenly across the asphalt (hat functions; the system is
  tridiagonal and well conditioned with every quarter sampled). No
  profile with too few samples to fix each place. The samples stop
  0.6 m short of the edges, so the edges carry on the slope of the
  quarter next to them. The profile is smoothed along the lap as the
  bank is.

## Consequences

No profile is measured on coarse terrain. The edges' heights are
extrapolated, not measured.
