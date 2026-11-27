# The ground casts shadows through a coarse caster that never rises above the ground drawn

- Status: accepted
- Code: `crates/track/src/caster.rs` (`ground_caster`, `CasterTile`, `CasterSurface`, `COARSE`, `TILE`, `BEYOND`, `MARGIN`, `FAR_DROP`, `LEVEL`)
- Issues: APE-144, APE-478

## Context

With a low sun the hills shade the valleys between them, so the ground
must cast in the sun's outer shadow cascades. But the ground also
receives, and the trees on a hillside up the sun must not shade the road
through the hill. Drawing the full ground into every cascade is too
dear.

## Decision

The caster is a coarse copy of the ground as drawn (the track's terrain
and the far land round it), cells of `COARSE` = 2 render-lattice steps
(~8 m), in square tiles of `TILE` = 32 cells so each cascade draws only
those it reaches.

- **Never above the ground drawn.** A caster above the surface it stands
  for would shadow that surface. Each vertex starts at the ground under
  it and is lowered by the most the coarse triangles round it rise above
  the ground at the finer points inside them (a valley's sag between
  vertices), and by `MARGIN` = 0.15 m. The coarse grid is aligned with the
  terrain's render lattice and its cells split along the same diagonal
  ((0, 0) - (1, 1)), so every lattice triangle lies in one coarse
  triangle and checking the lattice's vertices is enough. Where the
  ground is drawn finer than the lattice (APE-478,
  `terrain_mesh-refined-ground-cells.md`), the lattice itself is lowered
  by the most its cells rise above a vertex drawn inside them. The far land,
  drawn from its own coarser fields (~60 m grids, a few decimetres off the
  hills' smooth surface), is followed `FAR_DROP` = 1 m lower.
- **Only what can cast.** A heightfield shadows itself only where the
  line to the sun meets a slope steeper than the sun is high, which faces
  away from it: the shadow pass draws those back faces. Triangles less
  steep than `LEVEL` = 0.035 rad are left out: they could cast only for a
  sun lower still.
- **Reach.** The caster covers the far land `BEYOND` = 600 m past the
  track's own ground: a hill further out shades the circuit only for a sun
  lower than any the cascades still reach.

`CasterSurface` (tests) bins the triangles on a grid by their bounds,
widened by `SLACK` = 1 mm, far more than the 1e-9 barycentric tolerance,
so a point's bin holds every triangle that accepts it, in the same order:
the first found is the first a scan of every triangle finds.

## Consequences

The render lattice's diagonal and the caster's must stay the same, or
the "never above" check no longer holds between vertices. The dunes'
relief within 8 m cells lowers the caster by ~0.65 m on average at
Zandvoort.
