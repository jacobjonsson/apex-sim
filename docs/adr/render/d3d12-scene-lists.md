# Static meshes are kept as columns in draw order, and a view draws near to far

- Status: accepted
- Code: `crates/render/src/d3d12.rs` (`StaticMeshes`, `StaticMeshes::sort`, `FrameLists`, `ViewLists`, `sort_nearest_first`, `draw_order`, `in_draw_range`), `crates/render/src/lib.rs` (`StaticMesh::draw_range`)
- Issues: APE-101, APE-102, APE-111, APE-129, APE-147, APE-326

## Context

The ground's surfaces are the costliest to shade (several anisotropic texture layers,
the ground map) and cover most of a view. A steady frame must allocate nothing
(docs/ARCHITECTURE.md).

## Decision

Layout (APE-326):

- The static meshes are a column per field (docs/ARCHITECTURE.md rule 1), in the
  order the views draw them (`draw_order`). The frame's culling reads the origins,
  ranges, bounding spheres and roles; a draw reads its buffers and constants. Their
  material constants are worked out once, when added: a frame adds only each one's
  camera-relative translation.
- The sort is stable, so meshes sharing a buffer stay together.
- The lists a frame draws from are kept by the renderer and refilled every frame and
  view (cleared, then pushed to: their capacity stays). They hold indices, not
  references (rule 5), so they live in the renderer between frames.
- Sorting nearest first uses an unstable sort with the list index as tie-break: the
  order a stable sort gives, from a sort that needs no buffer.

Levels of detail (APE-102): a static mesh is drawn while the camera is at least
`draw_range[0]` and less than `draw_range[1]` from its `origin`. The levels of a patch
share that origin, so the next takes over exactly where one stops; measured from each
mesh's own bounding sphere, they overlapped or left gaps (flicker).

Draw order, near to far, so the depth test spares the shading of what is hidden:

- the cars; the crowns up close, their rims cut to leaves in their own pipeline
  (APE-129); the rest of the scenery: what stands on the ground (trees, stands,
  barriers) hides much of it, and drawn first lets the depth test skip the hidden
  ground (APE-111);
- the track before the terrain, which it lies in;
- plain grass (the far land's fields, kilometres off) last: much of it lies behind the
  terrain's hills, and shaded first it was shaded for nothing (APE-101);
- the hazy crowns (APE-147) after what is solid: they hide little, and drawn before
  the scenery, the terrain and the hills every one behind those was shaded too (0.84
  times the screen's pixels on a January bench). Nearest first;
- the leaf cards after what is solid (the crowns' cores hide most of them), nearest
  first, so the depth test spares what lies behind the leaves in front;
- then the ground quad, the skid marks and the sky.

## Consequences

A new kind of static mesh needs a place in `draw_order`, and new per-frame lists must
be reserved when meshes are added, not grown in a frame.
