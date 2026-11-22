# A car's glTF model is read by node names, in the car's ground frame, with one level of detail

- Status: accepted
- Code: `tools/drive/src/visual.rs` (`load`, `VisualModel`, `PARTS`, `shading`, `unsupported`, `EMISSIVE_SCALE`)
- Issues: APE-192, APE-388

## Context

`[visual] model` in a car file names a `.glb` whose parts replace the
procedural car's (`car_model.rs`). tools/blender/game_model.py writes them
from the scripted Blender cars; a hand-made model goes through Blender's
glTF exporter. The physics never sees it.

## Decision

Parts by node name (each node with everything under it):

- `body`: what rides on the sprung body, in the car's ground frame (x
  forward, y left, z up, the origin on the ground under the CG at design
  ride height; `apex_render::gltf` turns glTF's +y up into it). With a
  model body the procedural body, suspension, driver's arms and cockpit are
  not drawn.
- `wheel_front`, `wheel_rear`: the left wheel of each axle in its own
  frame: the axle along y, the outboard face to +y, the origin at the
  wheel's centre. The sim poses all four (the right ones turned half
  round).
- `steering_wheel`: turns about its node's x (along the column, forwards),
  positive to the left.
- `mirror_left`, `mirror_right`: the mirrors' glass; on the driver's car
  their faces towards the eye show the mirror images.
- `eye`: the driver's eye, for the cockpit camera.

One level of detail: `*_lod1`, `*_lod2` nodes are not read (APE-388: one
car on the track, never small in the picture) and are warned of.

Materials are glTF's metallic-roughness ones, the images as layers of the
car's arrays. Names with a meaning: `mirror*` is mirror glass, `rain_light`
is dark until the rain lights come on. Not drawn as the file says, with a
warning: alpha masks and blending (drawn opaque), emissive images (the
factor alone) and double-sided materials (one-sided, as the renderer culls
back faces).

Emission is scaled from glTF's units (Blender's strength, 1 as bright as a
white surface lit to 1) to the renderer's (1 as bright as a sunlit white
card) by `EMISSIVE_SCALE` = 0.5: the AV-21's rain light, strength 6 in
Blender, comes out as bright as the procedural car's lit lamp (3).

## Consequences

A model author must follow these node names and frames; anything else is
ignored with a warning.
