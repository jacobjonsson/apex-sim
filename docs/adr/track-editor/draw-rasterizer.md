# The software rasterizer draws lines as exact capsules and polygons by signed-area accumulation

- Status: accepted
- Code: `tools/track-editor/src/draw.rs` (`Canvas::polyline`, `Canvas::dashed`, `coverage`, `clip`)
- Issues: APE-412

## Context

`track-editor render` draws the browser's map in software so an agent
sees what Jacob sees. It needs antialiased lines and filled polygons, and
must stay fast and bounded for any input: whole laps at a close zoom,
stray points far off the canvas, points that are not finite.

## Decision

- Pixel (col, row) covers `[col, col + 1) x [row, row + 1)`; coordinates
  are pixels from the top-left corner.
- A line is a set of capsules (exact distance to each segment). A stroke's
  coverage is the max over its segments, kept in a mask and blended once
  in one colour, so joins do not double up.
- A polygon is filled by signed-area accumulation (Raph Levien's font-rs):
  each edge adds its signed area to the cells it crosses, and a running sum
  along each row gives exact coverage, as font rasterizers do it.
- A dashed line clips each segment to the canvas plus the pen
  (Liang-Barsky); the dash pattern runs on over the parts outside by
  arithmetic, so the work is bounded by what is on the canvas, whatever the
  line's length. A segment that is not finite is skipped, and dashes
  shorter than half a pixel are drawn half a pixel long.
- The dash loop is bounded at two pieces a period over the visible stretch
  (at most the canvas's diagonal), plus four. The bound also stops a loop
  that rounding could keep from ending.
- Labels use a 5 x 7 bitmap font.

## Consequences

A dashed line through a point far off the canvas draws the same pixels as
the part of it on the canvas, with its pattern unbroken. The loop bound
must stay if the dash code changes: the dashed line once looped endlessly.
