# The point index searches rings of cells with a bound that ends for any query point

- Status: accepted
- Code: `tools/track-editor/web/geometry.js` (`PointIndex.nearest`)
- Issues: APE-412

## Context

The nearest-station query runs on every pointer move. A point a continent
away once made the search loop for ever.

## Decision

The search walks rings of cells round the point's cell, clamped onto the
grid: a point far outside starts at the nearest cell, and cells k rings
out are still at least (k - 1) cells away. It stops once the best distance
is within what has been searched (everything not yet searched is at least
`ring * cell` away, or the point's own distance outside the grid), and
after at most the grid's size in rings, whatever the point's distance.

## Consequences

The query is bounded by the grid's size, not by how far the point is.
