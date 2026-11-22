# Baked occlusion is weakened under the sim's SSAO, and decals keep their triangles when parts are reduced

- Status: accepted
- Code: `tools/blender/game_model.py` (`_bake_atlas`, `export_glb`'s `reduce_part`)
- Issues: APE-192

## Context

A scripted car becomes a game model by baking its procedural materials
into atlases and reducing its meshes to triangle budgets (`TARGETS`).
The sim draws its own screen-space ambient occlusion over the model, and
decals (text, numbers) lie on curved paint.

## Decision

- Occlusion: the ORM image's red channel is `0.25 + 0.75 * ao`. A little
  baked ambient occlusion goes a long way under the sim's SSAO; baked at
  full strength it would darken crevices twice.
- Reduction: the body and each wheel are reduced to their budgets.
  Decals keep every triangle (reduced, their long faces would sag into
  the curved paint under them) and are laid again on the reduced paint.
  They may take up to a quarter of the budget, since text runs to many
  triangles; past that the decals are reduced too, before they are laid
  again.

## Consequences

The decals' share comes out of the part's budget, so heavy lettering
leaves fewer triangles for the paint beneath it.
