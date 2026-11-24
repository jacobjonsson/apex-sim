# Without measured ground, the terrain is a Shepard blend of the track's edge heights fading to z = 0

- Status: accepted
- Code: `crates/track/src/terrain.rs` (`Terrain::from_edges`, `Terrain::from_heightmap`, `height`, `height_and_gradient`, `CELL`, `SOFTEN`, `HOLD`, `FLAT`, `HEIGHTMAP_FADE`)

## Context

The ground off the track must follow the circuit up and down its hills
instead of sitting at z = 0 under an elevated section, with no new data
for a track that has no heightmap.

## Decision

Construction, deliberately conservative:

1. **Edge samples:** the heights of the grass at the end of the flat
   verge on both sides (banking and the grass drop included), every ~2 m
   of track.
2. **Regional surface:** a Shepard (inverse-distance) blend of those
   samples:

   ```text
   w = 1 / (d^2 + c^2)^2,   c = 10 m
   ```

   Near one stretch of track it is that stretch's edge height; between
   stretches it blends them; far away it tends to a broad average. Being
   a convex combination it never leaves the range of the samples: no
   invented hills or pits.
3. **Falloff:** multiplied by a smoothstep of the distance to the nearest
   sample, 1 within 60 m and 0 beyond 260 m, so the far landscape is still
   the z = 0 plane (and the renderer's ground plane still meets it). On a
   club circuit with ~5 m of elevation that is at most ~5 m over 200 m.
4. **Grid:** sampled every 4 m and interpolated with bicubic Catmull-Rom,
   so height and slope are continuous (no kinks at grid lines for a tire
   to ring on). The grid reaches past the falloff plus the bicubic
   stencil, so its border rows are exactly zero.

The track mesh's outer verge nodes are set to the terrain height under
them, and the contact surface takes the terrain's own height along the
verge's outer edge between them (see track-contact-surface-smoothing.md),
so the verge meets it without a step.

**Measured ground** (`[heightmap]`) uses the same bicubic grid at the
file's spacing; its outermost samples are zero, and it fades to z = 0
over `HEIGHTMAP_FADE` = 150 m inside its border (the importer builds it
so). The far land (`horizon`) is laid over that rim.

`height` is `height_and_gradient`'s height bit for bit (the same terms
summed in the same order), without the gradient.

## Consequences

The height-only path must keep the same summation order as the gradient
path, or contacts differ between the two queries.
