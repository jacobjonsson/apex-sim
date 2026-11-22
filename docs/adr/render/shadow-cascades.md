# The sun's shadow map has three reverse-Z cascades fitted round the car, drawn from closed casters' back faces and read with a 3x3 PCF

- Status: accepted
- Code: `crates/render/src/shadow.rs` (`Cascade::new`, `Cascade::fit`, `half_depth`, `reach`, `may_cast`, `CASCADE_RADII`, `CASCADE_HEIGHTS`, `CASCADE_HALF_DEPTHS`, `GROUND_CASCADES`, `TALLEST`, `CAR_REACH`, `SHARP_LEAVES`), `crates/render/src/d3d12.rs` (`create_shadow_pso`, `create_root_signature`'s shadow sampler, `LEAF_CASCADES`, the shadow pass in `Renderer::render`), `crates/render/src/shaders.hlsl` (`cascade_visibility`, `sun_visibility`, `shadow_proj`, `shadow_params`, `vs_leaves_shadow`)
- Issues: APE-135, APE-141, APE-144

## Context

The sun is a directional light, so each cascade is an orthographic view down the sun
direction. A low sun (APE-141, a January sun 13.6 deg up) stretches each cascade's
square into a strip along the ground, 1 / sin(elevation) times as long, and everything
standing in the strip was drawn into it. Shadow maps suffer acne (a surface shadowing
itself) and peter-panning (shadows detached from their casters). The shadows must be
soft at the edges, keep contact shadows and cost little on triple screens. The ground
as drawn is too fine to cast cheaply.

## Decision

### Cascades (`shadow.rs`)

- Half widths 3.5, 40 and 400 m (`CASCADE_RADII`). Cascade 0 is fitted tightly round
  the focus (the car with its shadow: at 56 deg a 1 m tall car throws 0.7 m; ~3.5 mm a
  texel at 2048^2, enough for the wheels, suspension and cockpit to shadow
  themselves); cascade 1 covers the track round it; cascade 2 the circuit within
  400 m (0.39 m texels: a tree's or a stand's shadow; buildings, trees, barriers, and
  the hills themselves once the sun is low).
- Each cascade's centre is snapped to whole texels along the light's axes in world
  space (f64), before going camera-relative, so shadows of things that do not move
  stay still while the cascade follows the car.
- Depth is reverse-Z like the main view: 1 nearest the sun, 0 farthest, cleared to 0,
  depth test GREATER, and a receiver is lit when its depth is at least the stored one.
  The shadow projection (`shadow_proj`) takes camera-relative world to shadow clip.

### Keeping a low sun in hand

- Depth follows the sun. The car's cascade is only as deep as the car and the ground
  within its radius (a point beyond uses the track's cascade, as at its sides); the
  others as deep as their strip reaches along the ground (radius / tan(elevation)),
  plus what stands `CASCADE_HEIGHTS` (3, 30, 80 m: the car and the kerb under it; the
  barriers, stands and trees by the track; the circuit's buildings and woods on its
  hills) above or below it, at most `CASCADE_HALF_DEPTHS`. Casters deeper than every
  receiver are culled, and those further up the sun than the tallest caster could
  throw a shadow onto a receiver: `TALLEST` = 80 m, a 35 m tree on a hill 45 m above
  the ground it shadows; its shadow is at most `TALLEST / sin(elevation)` long.
- The car's cascade draws only what is within `CAR_REACH` (6 m) up the sun of its
  receivers; they find the shadows of anything further in the track's cascade
  (`sun_visibility`). The car and anything beside it (a barrier, the next car) stay in
  its fine texels. A tree 40 m away that the low sun put on the line to the car drew
  its leaf cards into the car's 3.4 mm texels, a million texels a card, where the
  sun's own width (0.53 deg) blurs a shadow over 0.4 m anyway: 0.5 ms a frame there.
- Leaf cards are culled one by one in the vertex shader (`vs_leaves_shadow`): below
  the far plane, beyond the reach, or with a shadow that meets the ground before it
  reaches the cascade's receivers. Further up the sun than `SHARP_LEAVES` (20 m)
  beyond a cascade's near plane they draw their mean cover, not each leaf: at 20 m the
  sun's width blurs a shadow over 0.19 m, a leaf's length, and the leaves' shadows run
  together. Further still, only a share of the cards (20 m over the distance), each
  the darker: the same shade from fewer texels. In January's low sun the cards of the
  bare trees 70 m and more up the sun from the car were 0.15 ms of the track
  cascade's 0.27 ms.

### The ground's caster (APE-144)

The terrain, the track and the far land as drawn cast nothing. A coarse copy a little
under them (`apex_track::caster`, a heightfield of 8 m cells, its nearly level
triangles left out, a tenth of the terrain's triangles) is drawn into the track's and
the circuit's cascades (`GROUND_CASCADES`), before the leaf cards so that the depth
test spares the cards behind a hill. Its back faces are the slopes steeper than the sun
is high, turned from it: the slopes that shade what lies beyond them. Lying under the
ground, it never shadows the ground itself. The track's cascade draws whatever stands
up to `TALLEST / sin(elevation)` up the sun (a tree on a hillside), so it needs the
hill between it and the road too; the car's receivers find both there.

### The pass (`d3d12.rs`)

- The pass is depth only, from the sun, into one cascade's slice, and draws back faces
  (front faces culled, `create_shadow_pso`). Every caster is closed, so the depth
  stored is the far side of each object: a lit surface sits a whole thickness nearer
  the sun than its own shadow and cannot shadow itself (no acne), while its far side
  still meets the ground where it touches it (no peter-panning: contact shadows stay
  attached). Surfaces turned from the sun are dark from N.L anyway. The small
  slope-scaled bias and the shaders' normal offset cover smooth normals near the
  terminator.
- Reverse-Z: away from the sun is smaller depth, so the bias is negative.
- Depth clipping is off, so casters nearer the sun than the cascade's near plane are
  clamped onto it instead of lost.
- The shadow sampler is a bilinear depth comparison (2x2 PCF per tap): lit where the
  receiver's reverse-Z depth is at least the stored one.
- Leaf cards, cut to their leaves by a pixel shader and drawn with both faces, go into
  the inner cascades only (`LEAF_CASCADES` = 2): the outer one's texels (~0.4 m) only
  make noise of leaves, and the crowns' cores cast there. Each card is culled and
  thinned by its depth in the vertex shader, as above.

### The lookup (`shaders.hlsl`)

**Filter.** Sun visibility of one cascade (`cascade_visibility`) is the 3x3 bilinear
PCF with taps one texel apart (a 4x4 texel footprint), done in 4 taps. Per axis the
nine weigh the four texels from the one left of the point by 1 - f, 1, 1 and f (f the
point's fraction between texel centres):

```text
tap a: between texels 0 and 1, at 1 / (2 - f) past the first, weight 2 - f
tap b: between texels 2 and 3, at f / (1 + f) past the third, weight 1 + f
visibility = sum(wa * wb * tap) / 9
```

which is the same filter (APE-135: 0.035 ms less in the scene pass on triple screens;
the lookup is ~0.14 ms of it). A margin of the filter's width (3 texels) keeps every
tap inside the map.

**Bias.** The receiver is pushed out along its normal by 1.5 texels and towards the
sun by a texel's depth, which (with the pass drawing back faces) keeps acne off smooth
surfaces near the terminator without lifting contact shadows.

**Cascades.** The finest cascade that holds a point is used, blended into the next
over the last 20 % of each; the outer one fades out to lit, and past it nothing is
shadowed. Only casters at least `beyond` [m] nearer the sun than the point count
(APE-141): the car's cascade holds what is near it up the sun; anything further (a
tree on the line to a low sun) is in the track's cascade alone, filtered the same.

## Consequences

Every caster must be a closed mesh (`mesh.rs` builders are), and the shadow pass must
keep drawing back faces, or the bias no longer covers acne. The leaf cards' shadow
dither relies on the 3x3 filter (`shaders-foliage.md`).

The car's cascade texel is given as ~3.5 mm (cascade sizes) and 3.4 mm (the tree
case); 2 x 3.5 m over 2048 texels is 3.42 mm, so both round the same size.
