# Ambient occlusion and wet-ground reflections are marched in screen space from a half-resolution depth copy, the reflections reusing the last frame's

- Status: accepted
- Code: `crates/render/src/shaders.hlsl` (`ps_ao`, `ps_ao_depth`, `ps_ao_depth_mip`, `NearPlane`, `tap_depth`, `scene_alpha`, `decode_alpha`, `ps_ssr`, `ps_ssr_streak`, `ssr_history`, `ssr_frame`, `reflection_at`, `ps_composite`; constants `AO_*`, `SSR_*`, `RIPPLE_SPREAD`, `NEAR`), `crates/render/src/d3d12.rs` (`Targets::ao_depth`, `Targets::ssr`, `SsrHistory`, `SsrHistory::continues`, `SSR_CUT_DISTANCE`, `ssr_size`, `ao_size`, `ao_depth_mips`, `AO_DEPTH_MIPS`)
- Issues: APE-110, APE-111, APE-117, APE-122, APE-140, APE-405

## Context

The prefiltered sky alone made a puddle under trees or a stand shine
with sky and showed no car in the road (APE-110). Both passes must fit
the triple screens' budget, where every tenth of a millisecond counts.
The AO's taps and the reflections' rays read depth many times a pixel,
and what a scattered tap costs is the cache miss, not the arithmetic.

## Decision

### Depth

With reverse-Z and an infinite far plane, every view's depth buffer holds
`NEAR / view depth` (`NEAR` = 0.05 m, lib.rs `NEAR`). Both passes read a
copy of it at half resolution: each 2x2 block's top-left pixel, sample 0
(`ps_ao_depth`, d3d12.rs `Targets::ao_depth`), small and single-sampled
so the scattered taps stay in cache (APE-111). Read from the
multisampled buffer, the taps were scattered reads of a texture eight
times the size: 0.28 ms on triple screens.

Its mips (d3d12.rs `AO_DEPTH_MIPS`, `ao_depth_mips`) hold each 4x4, 8x8
and 16x16 block's top-left pixel's depth, for the AO's far taps and the
reflections' far steps (APE-117). Each is taken straight from the depth
buffer: a point, not an average, because an average of a car's edge and
the track behind it is a surface that is not there. So each mip is one
draw over the whole mip, whatever the views.

A tap's position is cheap: on the near plane (depth 1 holds view depth
`NEAR`) a point is an affine function of its pixel, and any point is that
one scaled by `1 / depth` (`NearPlane`): two multiply-adds and a divide
instead of a 4x4 unprojection (APE-117). Taps are kept to texels whose
pixel is in the view: on the triple screens a texel can straddle two,
and each view is its own frustum.

### Ambient occlusion

At half resolution (one texel per 2x2 pixels, d3d12.rs `ao_size`; the
composite upsamples).
A disk of `AO_SAMPLES` = 12 samples, 0.8 m in radius in the world (fewer
pixels further away, capped near the eye), each occluding by the cosine
between the normal and the direction to the surface it lands on, fading
with distance. A 4x4 ordered (Bayer) pattern of starting angles turns the
spiral of taps (golden angle apart), spreading 12 samples over 192
directions; the composite's 4x4 blur averages it away.

Cost is where the taps land: neighbouring texels turn their disks
differently, so far taps scatter and miss the cache (5760x1080:
0.165 ms with the disk capped at 160 pixels, 0.07 ms at 40). Hence the
mips (APE-117, as SAO: McGuire et al., "Scalable Ambient Obscurance",
2012): a tap stays on the finest within `2^AO_LOG_NEAR_TEXELS`
half-resolution texels; beyond, each doubling of the distance takes the
next mip.

The normal comes from the neighbouring texels on the flatter side of
each axis, so it does not bend across an edge. On the view's edge the
other side is chosen on the texels, not on a length that comes out zero
or on rounding against the centre (that made a normal of nothing, and
each view's border shaded as the compiler happened to round, APE-405).

### Telling the reflection pass where the ground is wet

Wet ground writes, in the scene's alpha, the sky-light share (0 .. 1)
plus twice a level 1 .. `SSR_LEVELS` (15) of smoothness:

```text
level = round(saturate(1 - roughness / SSR_ROUGHNESS) * SSR_LEVELS)
alpha = share + 2 * level        (so >= 2 on reflecting ground)
```

0 means too rough (rougher than `SSR_ROUGHNESS` = 0.4): the sky alone.
Below 0 stays a lamp's mark, 0 .. 1 the plain share. Half floats keep
the share to 1/64 below 32. Nothing else blends alpha (the see-through
passes keep it), so it survives to the composite. A puddle is the
smoothest wet ground (roughness 0.03, level 14); a wet line is level 12,
plain wet asphalt about 7.

### The march (`ps_ssr`)

From the AO's depth copy, at its columns and every other one of its rows
(APE-122, d3d12.rs `ssr_size`): a texel is 2 pixels wide and 4 tall; one
of its two half-resolution rows is marched each frame and the other the
next. A wet road's reflections are streaked up and down, so the rows
they skip are not missed. On triple screens the march and the streaks
took 0.12 ms at half resolution (the streaks' taps most of it), 0.068 ms
at this size. For a wet, smooth enough texel the reflected ray is marched in
screen space, where the reverse-Z depth runs linearly along it:

- `SSR_STEPS` = 16 steps growing with the square of the distance (fine
  near the surface, where a tyre meets its reflection), then halved
  `SSR_REFINE` = 4 times about the first step that went behind the scene;
- `SSR_BATCH` = 4 steps' depths fetched together, then tested in order;
- each step reads the coarsest mip whose texels are at most a quarter of
  the step, so the long far steps stay in cache; a hit found on a mip is
  checked on the finest before it counts;
- the march starts `SSR_START` = 3 pixels out: the depth is one sample
  per 2x2 block, and within the first one a ray leaving a surface at a
  grazing angle is already deeper than that sample, though still above
  the surface (it came out as the whole road reflecting itself);
- rays go at most `SSR_MAX_DISTANCE` = 80 m (150 m left puddles
  checkered with hits and misses: the steps grow too coarse to find a
  thin tree), and no further than a rough surface's blur lets anything
  show;
- the ray stays in its own view's rectangle;
- where the ray only passed behind something (a tree, a car seen from
  above) the hit is left well behind its front: a guess, as half the rays
  of a patch finding it by their steps came out as checkered blocks of
  dark.

Where it hits, the pass writes the change (hit minus sky, times the
specular reflectance, the haze's transmittance and how sure the hit is),
which the composite adds; where it misses the sky stays. A hit is less
sure towards the view's edges, at the ray's far end and on rougher
surfaces: past a blur of several metres it fades.

A rough surface tilts each texel's ray at random by about its lobe's
width, three times as far up and down (in the plane of incidence) as
sideways: at a glancing angle a rough lobe is drawn out towards the eye,
which is what streaks a wet road's reflections. Rain rings in a puddle
(APE-140) tilt the normal as the shading does: those `ripples` draws tilt
the sky and the ray; those too fine to draw tilt the ray alone, at
random by their slopes' spread (`RIPPLE_SPREAD` = 0.088: uniform over
+-half of it has their RMS slope, 0.025 per axis in full rain).

### Streaks and history (`ps_ssr_streak`)

The marched texels above and below each one are averaged as far as the
surface is rough (`SSR_STREAK` = 12 of the march's rows each way at
`SSR_ROUGHNESS`, at 1080 rows; none for a puddle), in at most
`SSR_STREAK_TAPS` = 5 taps each way, turning scattered hits into streaks
and far, sparse ones into a smear rather than speckles (APE-122). Only
texels of the same surface count: on a plane the reverse-Z depth runs
linearly down the column, so each tap is checked against this texel's
depth continued at its rate.

Then the last frame's reflections are blended in (APE-140): the frames
take turns writing `ssr_tex` and `ssr_b_tex`, and each frame marches the
other row with new tilts and steps, so together they fill in what one
leaves patchy. The last frame's value is looked up at two places: where
the surface was (the marched pixel unprojected now, projected with last
frame's `view_proj`, moved by the camera's move) and where this texel
was. A still thing's image lies beyond the surface, so it moves less
than the surface does, while a car alongside moves with the eye;
whichever is nearer this frame's counts. It is clamped to the range of
this frame's texels round this one (a car that drove off is not dragged
along), then `SSR_HISTORY` = 0.8 of it is kept.

There is no last frame across a cut (d3d12.rs `SsrHistory::continues`):
another camera (a screenshot's, or the chase view after the cockpit) or
other views (one screen after three). A camera that moves further than
`SSR_CUT_DISTANCE` (2.5 m) or turns more than a set angle in a frame has
cut: 90 m/s at 40 frames a second moves 2.25 m, a car spinning at
3 rad/s turns 0.05 rad a frame at 60, and the chase camera is 6.5 m
behind the car. A cut these miss is mostly caught by the depths, which
then disagree. New targets (after a resize) hold no last frame.

The reflection pass constants (`surface`, APE-140): x the frame number
mod 64 (the rays' jitter), y which row is marched, z 1 = the last
frame's can be blended in, w 1 = this frame's go to `ssr_b_tex`.

### Composite

The AO is upsampled with a 4x4 blur weighted by how near each texel's
depth is to the pixel's, so it does not bleed across edges. The
reflections are added per wet sample, tent-weighted by how near each
texel's centre is to the pixel (each pixel of a texel weighted alike
drew the texels as 2x4 blocks, APE-140), only from texels of reflecting
ground at about the pixel's depth, and only from its own view.

## Consequences

The SSR level encoding and the AO's sky share share one alpha channel;
see `shaders-frame-pipeline.md`. The texel layout (`ssr_size`) and
`AO_DEPTH_MIPS` are fixed in d3d12.rs and must match. The reflections
lag a frame of history and lose it at every cut; they are drawn only
while the track is wet.
