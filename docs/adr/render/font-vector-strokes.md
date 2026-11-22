# The front end's font is our own stroke font, defined by a small path language

- Status: accepted
- Code: `crates/render/src/font.rs` (`GLYPHS`, `parse`, `filleted`, `glyph_paths`, `draw_text`)
- Issues: none named

## Context

The front end needs text that is smooth at any size without textures, drawn through the
overlay's shaped quads.

## Decision

- Every glyph is a few strokes of one width (lines and circular arcs, round capped),
  so it is smooth at any size and its weight is just the stroke's width. The letters
  are squared-off rounds (straight sides joined by quarter circles) in the manner of a
  race number or a pit board, with a large x-height so body text reads small.
  Original, hand defined; digits are all one width, so times and numbers line up.
- Glyphs are in units where the capitals are 10 tall: baseline 0, x-height 7,
  descenders to -3. Each is a list of paths separated by `;`:

  ```text
  x,y x,y,r x,y ...        a polyline; a third number rounds that corner with a
                           fillet of radius r (shortened to fit the segments
                           beside it); a leading `z` closes it (every corner may
                           then be rounded)
  .x,y                     a dot
  a cx,cy,r,start,sweep    an arc, angles in degrees anticlockwise from +x (y up)
  ```

- The glyphs' y is up and their arcs anticlockwise; the overlay's y is down and its
  angles run clockwise. Drawing flips y, so an anticlockwise sweep becomes a
  clockwise one on screen.

## Consequences

`glyph_paths` gives the same strokes as plain geometry (a race number painted on a
car). A new character is a line in `GLYPHS`; the tests check every printable ASCII
character has its own.
