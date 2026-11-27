# Auto exposure follows a trimmed scene key, makes up part of a change in light, and can run on frame time

- Status: accepted
- Code: `crates/render/src/exposure.rs` (`AutoExposure`, `scene_key_in`, `target_exposure`, `COMPENSATION`, `TAU_OPEN`, `TAU_CLOSE`, `TRIM_DARK`), `crates/render/src/d3d12.rs` (`Renderer::set_fixed_frame_time`), `crates/render/src/shaders.hlsl` (`ps_luminance`)
- Issues: APE-148, APE-326, APE-453

## Context

The exposure should follow the light the way a driver's eyes do, without pumping at
every shadow, and a repeatable preview needs the same pixels from the same frames.

## Decision

- The GPU measures the scene (`ps_luminance`): the window is split into a 64 x 64
  grid of cells; each cell takes the mean log2 luminance of 4 x 4 samples (sample 0
  of each pixel, before exposure) and a weight, most in the middle of the view a
  little below centre (where the road is). The CPU takes it a frame or two later.
- The scene's key is the weighted mean of the cells' log luminance with the darkest
  5 % and the brightest 15 % of the weight left out, so the sun, a patch of bright sky
  or a dark stand alongside barely move it. The cells are sorted by key with the grid
  index as tie-break (an unstable sort into a list the caller keeps: the order a
  stable sort gives, allocating nothing, APE-326).
- The exposure it calls for makes up only part of a change in light
  (`COMPENSATION` = 0.75 of it, in stops): evening still looks like evening and a
  cloud's shadow is still a shadow, only not near black. Clamped to one stop below
  the midday exposure and four above.
- The exposure follows it smoothly in stops, opening up over `TAU_OPEN` (1.5 s, into
  shade) and closing down faster over `TAU_CLOSE` (0.5 s, back into sun), so a passing
  shadow or a gantry does not pump it. The first measurement is taken as it is.
- At the default midday sun the scene's key is `REFERENCE_KEY`, which gets the
  exposure the scene was tuned with, `BASE_EXPOSURE` (1.8).
- `set_fixed_frame_time` lets it adapt by a fixed time per frame metered instead of
  the clock, so the exposure is a function of the frames drawn alone and the same
  frames give the same pixels (`drive preview --repeatable`, APE-148).

## Consequences

`REFERENCE_KEY` is -3.6, the mean scene key over the robot's whole first lap of
Zandvoort in the default weather (14:00 on 20 June, sun 61 deg up, 25 % cloud):
`drive preview 130 --repeatable` gives -3.59; with `--clouds 0` it gives -3.68
(APE-453). It was -3.8, measured with `--clouds 0` on Brands Hatch GP and Apex
Park, both removed; against that, Zandvoort's midday was drawn 0.16 stops under
`BASE_EXPOSURE` (1.64 at the end of the lap, not 1.8). A change of track, sky
or the metering's weights moves the key: re-measure it the same way.
