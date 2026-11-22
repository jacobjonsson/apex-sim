# Wet ground darkens early, holds standing water in low spots and ripples in the rain

- Status: accepted
- Code: `crates/render/src/shaders.hlsl` (`water_at`, `ripples`, `wet_surface`)
- Issues: APE-146, APE-407

## Context

The weather (`effects.rs` `Weather`) sets a wetness and a rain rate for
the whole track. The ground must look damp, wet and flooded in the right
places from those two numbers.

## Decision

**Where the water is** (`water_at`): how wet a point is (0 .. 1) and how
much water stands there, from how low the spot lies (0 crest .. 1
hollow) and how rubbered in it is. Surfaces darken early: damp at half
wetness looks most of the way wet. Water stands in the low spots from
about half wetness, in a quarter of the surface when fully wet. Drying
(wet, no rain), the rubbered line dries first.

**How water changes a surface** (`wet_surface`): light that enters a
soaked surface is less likely to scatter back out (Lekner and Dorf 1988):
darker, by up to `porous` (how much water soaks into its pores: asphalt,
soil). The film of water smooths it: glossier, its grain shallower.
Standing water flattens and smooths it into a mirror; cavities hide less
sky once water fills them.

**Rain rings** (`ripples`): rings spreading in standing water from drops
landing on it, as a tilt of the water's normal: two layers of cells
(12 and 17 cm), each with a drop landing at a random point about once a
second; a ring (one wave) grows to under half a cell as it fades. The
rings fade out before they are too fine to draw (they shimmered as
dashed loops further away). The function keeps its loops (see
`shaders-entry-points-compile.md`).

## Consequences

The reflection pass reads the smoothness this produces through the
scene's alpha and tilts its rays by the rings' slopes
(`shaders-ssr-ao.md`).
