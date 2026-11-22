# A frame runs its passes in a fixed order over a camera-relative HDR scene whose alpha carries what the later passes need

- Status: accepted
- Code: `crates/render/src/d3d12.rs` (`Renderer::render`, `Targets`, `SceneProfiler`, `RenderOptions::count_scene_pixels`), `crates/render/src/shaders.hlsl` (`cbuffer Object` and `Frame`, `MAX_RADIANCE`, `lattice_hash`, `noise3`, `noise3_coarse`, `shade_detailed`, `shade_mirror`, `ps_crown`, `vs_fullscreen`)
- Issues: APE-110, APE-122, APE-135, APE-140, APE-222

## Context

Each pass reads what an earlier one wrote, and the GPU timings split the
frame by pass. The order and the resource states between passes are not
enforced by any type.

The shaders are compiled to DXIL (shader model 6.0) when apex-render is
built, by the pinned DXC (`build.rs`, `dxc.toml`), once for each MSAA
sample count, with `MSAA_SAMPLES` defined to it. Single-precision world
coordinates lose millimetres kilometres from the origin, procedural
patterns must not jump as coordinates wrap, and half floats overflow on
the brightest highlights.

## Decision

### Passes and states (`d3d12.rs`)

The frame, in order:

1. the sun's shadow map: one depth-only pass per cascade (`shadow.rs`);
2. the rear-view mirrors' images (`effects.rs`), each the scene drawn from the
   camera's reflection in its glass, into one HDR texture;
3. the 3D views (one, or one per physical screen), lit in HDR (radiance;
   units in `sky.rs`) into a multisampled RGBA16F target (alpha: see "The
   scene's alpha" below) and seen through the haze (aerial perspective):
   the opaque geometry, then the decals (skid marks) blended over it, then
   the sky and its clouds behind them;
4. with the depth read-only from here on, the see-through effects over every view:
   fence fabric, spoke blur, particles, rain;
5. screen-space ambient occlusion from the depth buffer, per view;
6. on a wet track, screen-space reflections on the wet ground, per view (`ps_ssr`,
   APE-110), at half the half resolution's height, then drawn out into vertical
   streaks as far as the surface is rough (`ps_ssr_streak`, APE-122) and blended with
   the last frame's (APE-140: each frame marches the other of a texel's two rows);
7. composite into the back buffer: AO, reflections, exposure and tone mapping per
   sample, averaged (the MSAA resolve), sRGB encoded with dither, then the drops on
   the visor over it, a quad each (worked out on the CPU, `effects::visor_drops`);
   and the scene's luminance on a small grid, read back a frame or two later for the
   auto exposure (`exposure.rs`);
8. the 2D overlay (the HUD) on top, untouched by exposure or tone mapping,
   and the frame is presented.

Between frames (and while the views draw) `hdr`, `ao` and `ao_depth` are render
targets and `depth` is depth-write; the AO and composite passes read them as shader
resources, and the frame puts them back to these resting states at its end.

The ground beyond every mesh is an 80 km quad under the camera (out to where the haze
has all but hidden it), just below the z = 0 plane (or the level set for the far land)
so terrain-level track geometry draws over it cleanly.

Profiling (APE-135): timestamps around the scene pass's draw groups in each view cost
nothing measurable (the scene pass's total was the same to 0.003 ms on triple
screens). Counting each group's pixels (`count_scene_pixels`) adds pipeline statistics
around every group, which stall the GPU between groups (0.2 ms more in the scene pass
on triple screens), so it is off by default and the groups' times are only fair
without it.

### Shaders (`shaders.hlsl`)

**Camera-relative.** Positions arrive camera-relative: the CPU subtracts
the camera position in double precision, so world-space distances in the
shaders are distances from the eye. Where a pixel's width matters
(`ps_crown`), it comes from the camera-relative position: the world
one's rounding (to 1/16 mm a thousand metres out) is felt up close.

**Wrapping world coordinates.** `camera.xy` is the camera's world xy
modulo 1000 m, and every texture tile divides 200 m, so the patterns stay
put as it wraps. Lattice noise is built to survive the same wrap:

- `lattice_hash` repeats every 2000 cells, so a pattern at 2 cells per
  metre stays put.
- `noise3` takes `cells` per metre as an integer dividing 2: the pattern
  repeats over 1000 m.
- `noise3_coarse` is at half a cell per metre; its lattice repeats every
  500 cells.

**The scene's alpha** carries, per sample:

- `0 .. 1`: the share of the sample's colour that is sky light (what
  ambient occlusion may take away);
- `< 0`: on a lamp, minus the share that is lamp light (its dark glossy
  body has next to none for the AO to take); the composite tone maps that
  light with its hue held (`tone`). A hot part's glow (`emitted`: a
  brake disc, APE-222) marks itself the same way;
- `>= 2`: on wet ground, how smooth it is as well (see
  `shaders-ssr-ao.md`).

Mirror glass shows the mirror's image (drawn from the camera's
reflection, so already lit and hazed), mirrored left to right, image k in
rows k / `MAX_MIRRORS` .. (k + 1) / `MAX_MIRRORS`. Lamps in it stay lamps
(their mark); it carries no sky share (the AO round the glass is not the
image's).

**Full-screen passes** draw one triangle per view and reuse the object
constants: `world` is the inverse of the view's `view_proj` (clip ->
camera-relative world) and `base` the viewport (x, y, width, height
[px]). The triangle is at depth 0 (reverse-Z: infinitely far), so the sky
pass's depth test keeps it behind everything drawn.

**Clamp.** Shaded values are clamped to `MAX_RADIANCE` = 60000: GGX at
roughness 0.03 lit by the sun peaks past half-float range, which would
store infinity and tone map to NaN.

## Consequences

- A new pass goes into this order with its states, its timestamp span
  (`gpu_stats.rs` `SPANS`) and the barriers that return its targets to
  their resting states.
- Any new procedural pattern in world xy must repeat on a divisor of
  1000 m (tiles on a divisor of 200 m), or it jumps when the camera wraps.
- Anything that blends alpha would break the AO, the reflections and the
  lamp tone mapping; the see-through passes keep alpha.
- The shader constants mirror Rust ones (`Detail`, `Layer`,
  `GROUND_TEXELS_PER_M`, `NEAR`, `AO_DEPTH_MIPS`, `ssr_size`, `Grade`,
  `effects::spoke_coverage`, `OverlayQuad::distance`): change both sides
  together.
