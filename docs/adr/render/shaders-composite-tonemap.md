# Each sample is tone mapped with ACES before the resolve, lamps keep their hue, and the image is graded and dithered

- Status: accepted
- Code: `crates/render/src/shaders.hlsl` (`tonemap`, `tone`, `grade_image`, `ps_composite`: the composite's tone mapping of emissive light and its dither), checked by `crates/render/tests/lamps.rs` and `crates/render/tests/sky.rs`
- Issues: APE-99, APE-108, APE-193

## Context

The scene is HDR and multisampled; the back buffer is sRGB. Bright
saturated lamps, slow gradients in the sky and the HUD all have to
survive the trip. The exposure the composite applies is metered as in
`exposure-metering.md`; the HUD drawn over it is in `overlay-sdf-quads.md`.

## Decision

**Tone curve.** ACES filmic (Stephen Hill's fit of the RRT and sRGB ODT).
Each sample is exposed and tone mapped, its sky light (alpha >= 0)
scaled by the ambient occlusion first; then the samples are averaged.
Resolving after the tone curve keeps the edges of bright sky and dark car
smooth.

**Lamps** (APE-99). ACES turns bright saturated colours paler (towards
white) and shifts their hue: an emissive pure green shift light came out
sRGB (156, 230, 102) rather than an LED's green, and the dash's shift
lights no longer read as LEDs. Lamp light (alpha < 0, minus its share)
keeps its own colour instead, scaled so its brightest channel is what
ACES makes of it: as bright, but not paler, however bright. So the
dash's shift lights, the start gantry's lamps and the like keep their
own colour. A sample at least half lamp light is held whole (the lens's
own reflection of the sky stays in it, faint): blended by the share, the
pale ACES lamp leaked into it (sRGB 21 of red in a pure green rather
than 13), more so through the haze.

**Grade** (APE-193, `Grade` in lib.rs), on the tone-mapped image as
displayed (sRGB-encoded): an S-curve on the luma about its middle
(`grade.x` of the way to a smoothstep), moving every channel alike so the
hues hold; then the colour about the new luma by `grade.y`.

**Dither** (APE-108). The shader encodes sRGB itself, with triangular
noise of +-1 step (two uniform numbers summed). Uniform noise of +-half
an 8-bit step left values on a whole step clean and the rest noisy: in
nearly flat sky, blocks whose mean sat on a whole step were clean while
the rest were noisy, and a slow gradient (the glow round the sun) showed
those bands as rings. Triangular noise is the same strength whatever the
value, wherever it sits between two steps, so a block whose mean is on a
whole step still has a good share of its pixels off it.

## Consequences

The lamp path depends on the alpha encoding in
`shaders-frame-pipeline.md`. `tests/lamps.rs` checks the dash's shift
light colours (green, amber, red) and a pure green at one and four times
the light keep their hue on screen. `tests/sky.rs` checks the dither on
a narrow view of nearly flat sky: in each 16 x 16 block a good share of
the pixels is off the block's step.
