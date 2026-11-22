# Gaps in a raster are filled by pull-push

- Status: accepted
- Code: `tools/track-import/src/geotiff.rs` (`Raster::fill_holes`, `pull_push`)
- Issues: APE-312, APE-355

## Context

AHN4's ground model has no data under buildings and water. The build,
the far land's canopy, roofs and bridges read heights off the ground, so
its gaps must be filled from round about.

## Decision

Pull-push: a pyramid of averages of the known cells (each coarse cell
the weighted mean of its 2 x 2), each gap then read bilinearly from the
first level that covers it. It is smooth across a building's footprint
or a pond, and linear in time. A raster with no data at all is left as
it is.

## Consequences

A filled gap is a smooth guess, not a measurement: a lake's bed reads as
its shore's level.
