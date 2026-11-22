# Detail kinds read their parameters from detail_params and the vertex uv by a fixed encoding

- Status: accepted
- Code: `crates/render/src/lib.rs` (`Detail`, `Material::detail_params`, `GrainAxis`, `MeshVertex::uv`, `TrackMap::rubber`, `GroundMap::texels`, `GroundMap::cover`), the shaders that read them
- Issues: APE-147, APE-151, APE-183, APE-359

## Context

`Material::detail_params` is three floats and the vertex uv two; each detail kind gives
them its own meaning, which the shaders read. The types do not say which.

## Decision

Vertex uv:

- Track surfaces carry their track coordinates in uv: lateral offset from the
  centreline [m] (positive left) and distance from the start line [m], which the
  `TrackMap` is looked up by.
- `Textured`: glTF's uv (u right, v down the image).
- `Spokes`: the disc's own coordinates [m] (x, z of the wheel, turning with it).
- `Mirror`: 0..1 left to right and bottom to top as the driver sees the glass.
- `Foliage`: uv.y 1 marks needles (a conifer, 0.8 as long), uv.x 1 marks plain
  (trunk, branches).
- `Leaves`: uv is the card's corner in the card's plane [m]; every vertex of a card
  has the same `position` (the card's centre), `normal` is the crown's outward normal
  there and `color` the leaves'.

`detail_params`:

- `Foliage`: [1 to cut the crown's rim to leaves (up close; drawn in a pipeline of its
  own), 2 to draw it as a see-through haze of twigs, or of needles where uv.y is 1, or
  of leaves (solid through the middle) where it is 2, thinning to nothing at its rim
  (a bare broadleaf's or a pine's crown from mid range out, APE-147, and a
  broadleaf's in leaf at mid range, APE-151; lit per vertex in a pipeline of its own,
  after the solid scene), else 0; 0; a leaf's length [m]].
- `Leaves`: [how densely the leaves fill the card, 0..1; the pattern, 0 broad leaves,
  1 needles or 2 bare twigs; a leaf's length [m]]. The card is turned to face the eye
  (the sun, in the shadow map).
- `Spokes`: [the angle swept in a frame (rad), spoke count, spoke half width (m)].
- `Mirror`: [the index of the `Effects::mirrors` entry].
- `Brushed` and `Turned`: [the anisotropy 0..1, the grain axis]. The axis is stored as
  the number of steps from z round the cycle z -> x -> y, so z (0) is the default.
- `Textured`: the layer of each slot (colour, orm, normal), -1 for none (APE-183).

Maps:

- `TrackMap::rubber`: 0 (clean) .. 255 (fully rubbered in), row by row from offset
  `-half_width`; column k covers distance `k * length / columns` onwards; the map
  wraps round the lap.
- `GroundMap::texels`: row by row from `origin` (x east, then y north): the ground's
  unit normal x and y (as `0.5 + 0.5 v`), how exposed it is (0 in a hollow, 0.5 level,
  1 on a crest) and how much of the sky it sees (1: all).
- `GroundMap::cover` (APE-359), on the same texels: the share of bare sand, marram
  grass, low scrub and paving (mown lawn the rest). Empty: lawn all over.

## Consequences

A change to any of these encodings changes the shader that reads it in the same commit.
