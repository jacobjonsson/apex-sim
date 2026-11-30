# A car's glTF model is read by node names, in the car's ground frame, with one level of detail

- Status: accepted
- Code: `tools/drive/src/visual.rs` (`load`, `VisualModel`, `PARTS`, `wheel_display`, `Mark`, `shading`, `alpha`, `EMISSIVE_SCALE`);
  `tools/drive/src/car_model.rs` (`ModelParts`, `load_visual`, `fit_warnings`, `CarMeshes::instances`, `wheel_display`);
  `tools/drive/src/cockpit.rs` (`CockpitDraw`, `strip_light`, `digit_segments`);
  `crates/render/src/lib.rs` (`Alpha`, `Material::cut_out`, `Material::see_through`)
- Issues: APE-192, APE-388, APE-306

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
  model body the procedural bodywork and mirrors are not drawn.
- `driver`, `suspension` (optional): a driver and suspension the model
  brings, drawn rigid with the body (under `body` or beside it; either
  needs a `body`).
- `wheel_front`, `wheel_rear`: the left wheel of each axle in its own
  frame: the axle along y, the outboard face to +y, the origin at the
  wheel's centre. The sim poses all four (the right ones turned half
  round).
- `steering_wheel`: turns about its node's x (along the column, forwards),
  positive to the left.
- `mirror_left`, `mirror_right`: the mirrors' glass; on the driver's car
  their faces towards the eye show the mirror images.
- `eye`: the driver's eye, for the cockpit camera, read only with a
  `driver` node.
- `shift_light_0` .. `shift_light_N`, `gear_digit` (empties under
  `steering_wheel`, optional): the places of the shift lights and the gear
  digit on the model's wheel, in its frame (the face towards the driver,
  -x); a node's scale sizes the lens or the digit (1: the display kit's,
  a 2.5 cm digit).

### What the sim still draws (the mixed mode)

A bought or commissioned car brings shapes and textures that the
procedural car cannot (2026-11-30, for the F4); the sim keeps what
moves or carries its state. So a model draws what it has and the sim
draws the rest, per part:

- No `driver`: the sim's driver (helmet, visor and its trim, suit, HANS,
  the arms on the wheel) and his harness, placed by the car's body file
  (`[driver] at`, `[cockpit] wheel` and its grips: the body file still
  says where the man sits and holds the wheel, its `[[part]]`s are not
  drawn). The cockpit camera's eye is then the body file's, inside the
  helmet; a model's `eye` is not used, as the helmet's culling needs the
  eye inside it.
- No `suspension`: the sim's moving links, uprights, springs and discs
  between the body file's pivots. A model's static arms would not follow
  the wheels' travel, so a converted model leaves them out.
- No `wheel_front` / `wheel_rear`: the sim's tyres, rims and spoke blur.
- No `steering_wheel`: the body file's cockpit kit (wheel, display or dash,
  shift lights). With one: the model's wheel turns with the steering, the
  sim lights its marked shift lights (any number, spread over the same
  rpm window and colours as the kit's ten, `strip_light`) and shows the
  gear on its marked digit; the hands still hold the grips the body file
  says, so loading warns when the model's wheel is over 3 cm from there
  or its column over 5 deg off (`fit_warnings`).
- The livery's skin is built whenever the sim draws its driver (his
  helmet and suit carry it).

A car file may name a model kept outside the repo (`data/raw/`, a paid
licence that does not allow it to be published): a missing file is
warned of and the procedural car drawn. `drive ... --model FILE|none`
(and `drive fixtures --model FILE`) puts a model on a car for one run
without editing its car file, a frozen input of its reference envelope.

One level of detail: `*_lod1`, `*_lod2` nodes are not read (APE-388: one
car on the track, never small in the picture) and are warned of.

Materials are glTF's metallic-roughness ones, the images as layers of the
car's arrays. Names with a meaning: `mirror*` is mirror glass, `rain_light`
is dark until the rain lights come on.

Alpha and sides as glTF says (APE-306):

- `MASK` is cut out (`Alpha::CutBelow`, the base colour factor's alpha
  folded into the cutoff), per MSAA sample along the edge, in the shadow
  map too.
- `BLEND` is drawn see-through after the opaque scene with the glass and
  the blurred spokes, farthest first by each part's centre (whole parts,
  not triangles: a part that overlaps itself may show its far side over
  its near one).
- `doubleSided` draws both faces, the back one lit with its normal turned
  round; one-sided cut-out and blended parts still drop their back faces.
  Masked and double-sided parts go through their own unculled pipeline,
  so the opaque car keeps back-face culling and early depth.
- An emissive image is a layer of the colour array (it is sRGB as the
  colour is), multiplying the emissive factor as glTF's spec says.

Emission is scaled from glTF's units (Blender's strength, 1 as bright as a
white surface lit to 1) to the renderer's (1 as bright as a sunlit white
card) by `EMISSIVE_SCALE` = 0.5: the AV-21's rain light, strength 6 in
Blender, comes out as bright as the procedural car's lit lamp (3).

## Consequences

A model author must follow these node names and frames; anything else is
ignored with a warning.
