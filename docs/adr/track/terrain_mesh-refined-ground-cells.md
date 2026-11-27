# The ground is drawn in 4 m cells, split down to 0.5 m only where a cell misses the felt ground

- Status: accepted
- Code: `crates/track/src/terrain_mesh.rs` (`GroundMesh`, `TrackBlocks`, `RENDER_TERRAIN_TOLERANCE`, `RENDER_TERRAIN_DEPTH`, `GROUND_REACH`, `Track::terrain_render_mesh`, `Track::terrain_render_lattice`)
- Issues: APE-478

## Context

Off the track mesh a tire feels `Terrain::height`, a bicubic Catmull-Rom
surface through the heightmap (2 m at Zandvoort). The ground was drawn
from every second sample (`RENDER_TERRAIN_CELL` = 4 m) as flat quads. In
the dunes the surface changes within 4 m, so the grass drawn was up to
1.88 m off the ground a car lands on: 864 terrain `surface_mismatch`
findings in `validate zandvoort`, 340 over 0.5 m. Drawing every cell at
2 m (1.13 M triangles, 4x) still left 58, three over 0.5 m: a cubic
between 2 m samples is not flat at 2 m either.

The other way round, making the tires feel the drawn cells, would change
the ground every verge is built onto and every frozen envelope input
(Zandvoort) for no gain in truth: neither is the measured land.

## Decision

The felt ground stays as it is and the drawn ground follows it.

- Each 4 m block is a quadtree of up to `RENDER_TERRAIN_DEPTH` = 3
  splits (4, 2, 1, 0.5 m). A cell splits while its flat triangles miss
  the bicubic by more than `RENDER_TERRAIN_TOLERANCE` = 0.16 m at the
  validator's points (each triangle's centroid and the three points
  between it and its corners), its edges' quarter points and its
  centre. Points on the track mesh are skipped: the ground there is
  drawn under the track.
- Only blocks within `GROUND_REACH` = 40 m of the track mesh split
  (the mesh's bounding boxes marked on the block grid, widened by a
  disc), and one block more: a fine cell beside a coarse one takes the
  coarse edge's height, so the coarse error stops a block outside the
  reach the validator judges. Beyond it no car lands and the dunes stay
  in 4 m cells (splitting the whole grid: 636 k triangles, GPU frame
  +11..14 %, mirrors +40 %). 0.12 m gave the same findings for 782 k
  triangles, 0.2 m left 13 warnings.
- The mesh is conforming: no T-junction. A vertex inside a bigger
  neighbour's edge takes the height along that edge, and the bigger cell
  is fanned through it within each of its two triangles, so the bigger
  cell's surface is unchanged and the rasteriser sees no crack.
- Vertices on the heightmap's nodes keep the node's height and the
  terrain's normal, so a block that does not split is drawn exactly as
  the 4 m mesh was. A vertex between nodes that lies under the track is
  sunk like the nodes (`TERRAIN_UNDER_TRACK`) and given an upward
  normal: at 0.5 m against a steep cut (Zandvoort's main straight, s 18)
  the sunk vertices zig-zag, and the terrain's own normal there faced
  away from some of their triangles.
- Every cell splits along the same diagonal, (0, 0) - (1, 1), so each
  fine triangle lies inside one triangle of its 4 m block. The caster's
  lattice (`terrain_render_lattice`) is lowered at each corner by the
  most the block's 4 m triangles rise above any vertex drawn inside
  them, so it never rises above the drawn ground (the caster's ADR).

## Consequences

`validate zandvoort`: terrain findings within 40 m of the track 183
(97 fail, worst 1.88 m) -> 0; terrain triangles 282,150 -> 364,956. Smooth ground (the made-up terrain of a track without
a heightmap) keeps its 4 m cells. Vertices sit on a unit grid an eighth
of a block apart, so any sample spacing splits the same way.
