# Particles, rain, spoke blur, glass, visor drops and mirrors are drawn only where they show, from formulas the CPU and shaders share

- Status: accepted
- Code: `crates/render/src/effects.rs` (`Weather`, `RAIN_BOX`, `RAIN_FALL`, `RAIN_SHUTTER`, `rain_offset`, `visor_drops`, `MIRROR_SIZE`, `Mirror`, `Mirror::screen`, `spoke_coverage`), `crates/render/src/shaders.hlsl` (`spoke_coverage`, `ps_spokes`, `shade_glass`, `shade_mirror`, `vs_particle`, `ps_particle`, `PARTICLE_*`, `vs_rain`, `ps_rain`, `vs_visor_drop`, `ps_visor_drop`, `VISOR_CELLS`)
- Issues: APE-121, APE-236

## Context

See-through effects are drawn after every view's opaque scene and sky,
with the depth buffer read-only (and readable). Large faint quads near
the eye can cost most of a frame. The geometry and the formulas the
shaders share live in `effects.rs`, where they can be tested.

## Decision

**Spoke blur.** A disc in the spokes' plane shaded like the rim, as
opaque as the spokes cover each point over the frame. The coverage is
the share of a turning wheel's spoke ring covered at an angle and
radius, averaged over the angle it turns while a frame is seen: at no
sweep the spokes themselves (1 on one, 0 between); swept by a whole
pitch or more an even blur, the spokes' share. Spokes cover
`[k P - a, k P + a]`; the coverage is the integral of that from the
start to the end of the sweep, over the sweep. `effects.rs`
`spoke_coverage` and the shaders' `spoke_coverage` are the same formula.
The sweep is at least the angle a pixel spans, so slow spokes stay
anti-aliased.

**Clear glass.** What it reflects of the sky and the sun, as much as
Fresnel says (4 % square on, all of it grazing), over what is behind it.
Blended as `colour * alpha + behind * (1 - alpha)`, so alpha is the
reflectance and the sun's glint goes in over it.

**Particles** (`particles.rs`): one camera-facing quad each, lit once at
its centre in the vertex shader (sun through the shadow map and the
clouds, scattered forward by the droplets, dust or smoke with a
Henyey-Greenstein phase plus an even multiply-scattered share; the sky's
light), seen through the haze. The pixel shader gives a soft, puffy shape
and fades it where it meets the scene behind and near the eye.

A puff passing the eye covers much of the view, and an old one has grown
big and faint: their many pixels cost most of the pass and spiked it as
the spray swept past the camera (APE-121). Each fades out as its radius
grows from `PARTICLE_FADE_SIZE` to `PARTICLE_CULL_SIZE` of the view's
half-height, sooner the fainter it is (by the square root: a puff's cost
is its area, what it adds its opacity). One that would not show is not
drawn at all (every corner at one point outside the view); the rest are
drawn only out to where they are dense enough to see (`particle_extent`).

A spark (APE-236) is a burning grain of titanium off a plank's skid: its
own light (a black body's glow, from the CPU), drawn as the streak it
makes over an exposure, widened to a pixel and fainter by as much.

**Rain.** Streaks of the drops in a box round the camera, each drawn from
where it was a shutter time ago to where it is, through the air rushing
past (the camera's velocity): falling straight at a standstill, flying at
the eye at speed. A drop is thinner than a pixel: widened to one, its
opacity scaled down by as much. Lit by the sky (water refracts what is
round it) and a glint of sun. The numbers (`effects.rs`):

- `rain` 1 is heavy rain, about 15 mm/h.
- The box of rain round the camera is 25 m (`RAIN_BOX`), a divisor of
  1000 m like the shaders' other world patterns, so it does not jump
  where world coordinates wrap.
- Drops fall at 6.5 m/s (`RAIN_FALL`): ~2 mm drops in still air.
- A streak is drawn over 1/60 s (`RAIN_SHUTTER`): what the eye blurs a
  falling drop into (a frame at 240 Hz would show dots).

**Visor drops** (APE-121). A few centimetres from the eye drops are far
out of focus: each is a blurred lens over the scene, showing it upside
down and smaller, darker at its rim.

- Screen cells of 1/18 of the window's height each hold a drop now and
  then, coming and going by the cell's own clock; more in heavier rain.
  Standing still they sit for seconds; at speed the air blows them across
  the visor and they come and go quickly.
- The CPU works out once a frame which cells hold one, where, how big and
  how old (`effects::visor_drops`), and each is drawn as a quad over the
  composited image, blended into the back buffer's sRGB view (in linear
  light). Only the drops' own pixels pay for them. The composite used to
  look for them at every pixel, in the nine cells round it, hashing each
  two or three times, which with the lens code alongside cost 0.26 ms a
  frame on triple screens.
- The CPU uses the shaders' clock (seconds modulo 1000, in single
  precision) and their hashes (`pcg`, `hash2`), so both agree.

**Mirrors.**

- A mirror's image is drawn from the camera's reflection in the glass,
  looking through the glass (an off-axis frustum, like a screen's), with
  the near plane on the glass (a hair beyond) so what is behind it (its
  housing) is cut away: what the glass shows from wherever the camera is.
  Not drawn while the camera is behind the glass.
- Seen from behind, the glass's right is the eye's left: the image comes
  out mirrored, and the glass shows it at u = 1 - u (`shade_mirror`).
- Each image is 256 x 128 px: a little above what the glass covers on a
  1080p screen from the cockpit (~140 x 75).

## Consequences

A change to any of the formulas in `effects.rs` changes the shader's
twin with it; spoke coverage must stay the same formula on both sides.
The CPU tests check the formulas, the GPU test `tests/effects.rs` the
drawing. These passes must not write alpha (`shaders-frame-pipeline.md`).
