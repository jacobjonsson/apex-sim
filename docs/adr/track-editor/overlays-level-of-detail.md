# The map and the profiles draw at the screen's resolution, not the track's

- Status: accepted
- Code: `tools/track-editor/web/overlays.js` (`cached`, `drawTrack`), `tools/track-editor/web/profiles.js`, `tools/track-editor/web/geometry.js` (`simplify`, `lodTolerance`)
- Issues: APE-412, APE-424

## Context

A track has thousands of stations, each with edges, kerbs and run-off; the
map and the profiles redraw on every pan, zoom and cursor move.

## Decision

- The map's polylines are `Path2D` objects cached per level of detail
  (Douglas-Peucker at about half a device pixel), so a frame is a few dozen
  stroke and fill calls whatever the zoom; labels are placed in screen
  space.
- Each profile pixel column draws the min-max of its stations, so the
  whole lap is a few thousand line segments.

## Consequences

Drawing cost follows the screen size, not the track's.
