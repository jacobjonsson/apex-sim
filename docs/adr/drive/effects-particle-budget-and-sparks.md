# What the wheels throw is emitted from the car's state on the simulation's clock, within a budget, and the plank's sparks follow its wear

- Status: accepted
- Code: `tools/drive/src/effects.rs` (`WheelEffects`, `CarEmitter`, `rates`, `denser`, `bigger`, `shorter`, `BUDGET`, `SPARK_GRAIN`, `SPARK_RADIUS`, `SPARK_IGNITION`, `throw_sparks`)
- Issues: APE-236, APE-386, APE-388

## Context

The renderer shows spray and a mist of fine droplets off a wet track, dust and grass clippings off it, stones from a gravel trap, smoke from a sliding tire, and sparks from a plank scraping the road. Particles cost most of their pass when they are big on the screen. Rendering only: nothing here feeds back into physics.

## Decision

- Emission comes from each wheel's state: its surface, its speed over the ground, and how hard it slides (the same friction energy per metre the skid marks follow). The particles are simulated by `apex_render::particles` on the simulation's clock, so a paused replay holds still; a jump in simulated time (a reset, a seek) clears them.
- The car throws up to `BUDGET` (2400) particles alive at every quality preset; its wet spray at full speed is about 1700. Past that, it throws a share of what it would, each particle standing in for the ones left out:
  - denser by the square root of the share (at most 2.0; mist at most 1.3, since a big faint puff made much denser shows as a ball hanging over the track), so a thinned plume keeps some of its body;
  - growing faster by the fourth root (at most 1.8), so its few puffs overlap into a plume rather than show as blobs; each covers more pixels, so the pass costs the share's square root of what the whole spray would;
  - living a shorter share of their time (at least 0.5): old puffs stream back past the camera, each big on the screen, and cost most of the pass; shortening them to half took a pack's share of it from 0.086 to 0.028 ms on triple screens.
- Far off or behind the camera (in the mirrors at most) the car throws a few big puffs of mist only.
- Sparks (APE-236) are the titanium the plank's skids lose, one particle per grain, so their number follows the wear (load times sliding speed). A grain is ~0.3 mm across [est: the fine end of grinding sparks], pi/6 d^3; drawn as the burning grain in its flame, ~0.6 mm across [est]. Titanium torn off lights only when the skids slide fast: from 3 m/s, always from 12 m/s [est: grinding titanium sparks above a few m/s]. Sparks are few and brief: they are outside the budget, and not thrown when the car is far off. They bounce on the road as drawn, since the render mesh can stand a few centimetres off the physics' surface.

## Consequences

The spark estimates are marked est and wait for better data; the shot that waits for sparks (`preview_sparks.png`) depends on them.
