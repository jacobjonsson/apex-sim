# A car's texture atlas stores the point of the car each texel shows, so paint is placed in metres

- Status: accepted
- Code: `tools/drive/src/skin.rs` (`Layout`, `pack`, `bake`, `Bake`, `GUTTER`)
- Issues: APE-183

## Context

The livery (stripe, numbers, sponsors, seams) must land in the same place
on the car whatever its mesh layout, including a model made in Blender
with its own.

## Decision

Every part comes with texture coordinates in metres over its surface
(`mesh::loft` and `mesh::lathe` give them, along and round). A `Layout`
shelf-packs the parts' rectangles into one square image at one density
(texels per metre, the highest up to a maximum that fits) and maps each
part's coordinates into its rectangle. `bake` then draws the parts into
the atlas, storing for each texel the point of the car it shows and the
surface's normal there, and spreads them `GUTTER` (8) texels past each
part's edge, so the coarser mips never mix two parts' paint.

The livery is then painted in the car's own coordinates (a stripe so wide
along the top, a number centred here on the sidepod), never by placing
things in the image by hand.

## Consequences

A model whose layout changes paints the same. Paint that needs a position
must be expressed in the car's frame.
