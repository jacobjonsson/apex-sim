# The centreline is a closed centripetal Catmull-Rom spline resampled at even arc length

- Status: accepted
- Code: `crates/track/src/spline.rs` (`resample_closed`, `resample_open`, `segment`)

## Context

A track's centreline is given as control points, some placed by hand;
the build needs cross-sections an even distance apart.

## Decision

The curve through the points is a centripetal Catmull-Rom spline
(alpha = 0.5, evaluated by the Barry-Goldman pyramid). Centripetal
parameterisation never forms cusps or loops between control points,
unlike uniform Catmull-Rom, so a hand-placed centreline stays
well-behaved. Only x, y, z set the spacing; any further values per point
(bank, width, the profile) are carried along. The curve is resampled at
even arc length, the spacing adjusted so a whole number fit.

## Consequences

Next to a sudden step in a per-point value (a width) the spline
overshoots a little.
